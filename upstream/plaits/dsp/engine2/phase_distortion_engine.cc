// Copyright 2021 Emilie Gillet.
//
// Author: Emilie Gillet (emilie.o.gillet@gmail.com)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//
// Phase distortion and phase modulation with an asymmetric triangle as the
// modulator.

#include "plaits/dsp/engine2/phase_distortion_engine.h"

#include <algorithm>

#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void PhaseDistortionEngine::Init(BufferAllocator* allocator) {
  modulator_.Init();
  shaper_.Init();
  temp_buffer_ = allocator->Allocate<float>(kMaxBlockSize * 4);
}

PLAITS_COLD_INIT_ATTR void PhaseDistortionEngine::Reset() {
  
}

// A BLEP correction after a suspended output resumes can leave a
// negative phase even after the quarter-cycle offset. Interpolate
// between the two surrounding cells, including across phase zero.
struct SineCell {
  float base;
  float delta;
};

static inline SineCell ReadSineCell(float phase) {
  const float cell = phase * kSineLUTSize;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  int lower;
  __asm__("%0 = ftoi(%1) (floor)" : "=r"(lower) : "r"(cell));
#else
  const int lower = static_cast<int>(__builtin_floorf(cell));
#endif
  const float fraction = cell - static_cast<float>(lower);
  int index = lower & ((1 << kSineLUTBits) - 1);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep the cell index intact for both scaled loads.
  __asm__("" : "+r"(index));
#endif
  const float base = lut_sine[index];
  return {base, (SineNextTap(index) - base) * fraction};
}

static inline float DownsamplePair(const float* phase) {
  const SineCell a = ReadSineCell(phase[0] + 0.25f);
  const SineCell b = ReadSineCell(phase[1] + 0.25f);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  {
#pragma clang fp reassociate(off)
    // Preserve the order of additions in the R3 two-sample mix.
    return 0.5f * ((a.base + b.base + a.delta) + b.delta);
  }
#else
  return 0.5f * ((a.base + a.delta) + (b.base + b.delta));
#endif
}

void PhaseDistortionEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = 0.5f * NoteToFrequency(parameters.note);
  const float modulator_f = min(0.25f, f0 * SemitonesToRatio(Interpolate(
      lut_fm_frequency_quantizer,
      parameters.harmonics,
      128.0f)));
  const float pw = 0.5f + parameters.morph * 0.49f;
  const float amount = 8.0f * parameters.timbre * parameters.timbre * \
      (1.0f - modulator_f * 3.8f);
  
  // Upsample by 2x
  float* synced = &temp_buffer_[0];
  float* free_running = &temp_buffer_[2 * size];
  // OUT is the synced oscillator alone and AUX the free-running one alone.
  // An output the caller does not read is not rendered; its oscillator keeps
  // its phase relation to the other one.
  // Release before hold: a jump from one end to the other does both, and
  // the side that comes back is the reference for the one that stops.
  if (parameters.resume & ENGINE_SKIP_AUX) {
    modulator_.ReleasePhase(shaper_.master_phase());
  } else if (parameters.resume & ENGINE_SKIP_OUT) {
    shaper_.ReleasePhase(modulator_.master_phase());
  }
  if (parameters.suspend & ENGINE_SKIP_AUX) {
    modulator_.HoldPhase(shaper_.master_phase());
  } else if (parameters.suspend & ENGINE_SKIP_OUT) {
    shaper_.HoldPhase(modulator_.master_phase());
  }
  if (parameters.skip) {
    const bool main = !(parameters.skip & ENGINE_SKIP_OUT);
    float* phase = main ? synced : free_running;
    float* destination = main ? out : aux;
    if (main) {
      shaper_.RenderPhaseDistortion<true, true>(
          f0, modulator_f, pw, amount, phase, 2 * size);
    } else {
      modulator_.RenderPhaseDistortion<false, true>(
          f0, modulator_f, pw, amount, phase, 2 * size);
    }
    for (size_t i = 0; i < size; ++i) {
      destination[i] = DownsamplePair(phase);
      phase += 2;
    }
    return;
  }
  shaper_.RenderPhaseDistortion<true, true>(
      f0, modulator_f, pw, amount, synced, 2 * size);
  modulator_.RenderPhaseDistortion<false, true>(
      f0, modulator_f, pw, amount, free_running, 2 * size);
  
  for (size_t i = 0; i < size; ++i) {
    out[i] = DownsamplePair(synced);
    aux[i] = DownsamplePair(free_running);
    synced += 2;
    free_running += 2;
  }
}

}  // namespace plaits
