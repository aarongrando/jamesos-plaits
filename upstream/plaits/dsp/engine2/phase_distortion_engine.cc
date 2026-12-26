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
  steady = true;
  modulator_.Init();
  shaper_.Init();
  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize * 2);
}

PLAITS_COLD_INIT_ATTR void PhaseDistortionEngine::Reset() {
  
}

// One output: a sine read a quarter cycle ahead at twice the sample rate.
// A BLEP correction can leave a negative phase, which wraps in the word.
template<bool enable_sync>
static __attribute__((always_inline)) inline void RenderOutput(
    VariableShapeOscillator* oscillator, float f0, float modulator_f,
    float pw, float amount, float* phase, float* out, size_t size) {
  if (oscillator->TryPhaseDistortionHeld<enable_sync>(
          f0, modulator_f, pw, amount, out, size)) {
    return;
  }
  oscillator->RenderPhaseDistortion<enable_sync, true>(
      f0, modulator_f, pw, amount, phase, 2 * size);
  const auto read = [](float x) __attribute__((always_inline)) {
    return SinePhaseWord<true>(
        (static_cast<uint32_t>(static_cast<int32_t>(x * 134217728.0f)) << 5) +
            0x40000000u);
  };
  for (size_t i = 0; i < size; ++i) {
    out[i] = 0.5f * (read(phase[0]) + read(phase[1]));
    phase += 2;
  }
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
  if (!(parameters.skip & ENGINE_SKIP_OUT)) {
    RenderOutput<true>(
        &shaper_, f0, modulator_f, pw, amount, temp_buffer_, out, size);
  }
  if (!(parameters.skip & ENGINE_SKIP_AUX)) {
    RenderOutput<false>(
        &modulator_, f0, modulator_f, pw, amount, temp_buffer_, aux, size);
  }
}

}  // namespace plaits
