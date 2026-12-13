// Copyright 2016 Emilie Gillet.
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
// Windowed sine segments.

#include <algorithm>

#include "plaits/dsp/engine/grain_engine.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void GrainEngine::Init(BufferAllocator* allocator) {
  grainlet_[0].Init();
  grainlet_[1].Init();
  // vosim_oscillator_.Init();
  z_oscillator_.Init();
  dc_state_[0] = dc_state_[1] = 0.0f;
}

PLAITS_COLD_INIT_ATTR void GrainEngine::Reset() {
  
}

void GrainEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float root = parameters.note;
  const float f0 = NoteToFrequency(root);
  
  // OUT uses the grainlet pair and AUX uses the Z oscillator. Each has
  // its own filter state. When either side stops rendering, its carrier
  // keeps its phase relation to the other side's.
  // Release before hold: a jump from one end to the other does both, and
  // the side that comes back is the reference for the one that stops.
  if (parameters.resume & ENGINE_SKIP_AUX) {
    z_oscillator_.ReleasePhase(grainlet_[0].carrier_phase());
  } else if (parameters.resume & ENGINE_SKIP_OUT) {
    const float running = z_oscillator_.carrier_phase();
    grainlet_[0].ReleasePhase(running);
    grainlet_[1].ReleasePhase(running);
  }
  if (parameters.suspend & ENGINE_SKIP_AUX) {
    z_oscillator_.HoldPhase(grainlet_[0].carrier_phase());
  } else if (parameters.suspend & ENGINE_SKIP_OUT) {
    const float running = z_oscillator_.carrier_phase();
    grainlet_[0].HoldPhase(running);
    grainlet_[1].HoldPhase(running);
  }
  // Both DC blockers use the same cutoff. Only their histories differ.
  const float g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(0.3f * f0);
  const float gi = stmlib::PositiveReciprocal(1.0f + g);
  auto high_pass = [](float* samples, float& dc_state, size_t size,
                      float g, float gi)
      __attribute__((noinline)) {
    float state = dc_state;
    const auto process = [&](float& sample) __attribute__((always_inline)) {
      const float in = sample;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // R3 rounds the product before adding it to the accumulator.
      __asm__("%0 += %1 * %2 (f)" : "+r"(state) : "r"(in), "r"(g));
      state *= gi;
      sample = in - state;
      __asm__("%0 += %1 * %2 (f)" : "+r"(state) : "r"(sample), "r"(g));
#else
      const float lp = (g * in + state) * gi;
      state = g * (in - lp) + lp;
      sample = in - lp;
#endif
    };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Unroll the common block length. Longer or shorter calls use
    // the same recurrence and preserve its rounding at every frame.
    if (size == kBlockSize) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) process(samples[i]);
      dc_state = state;
      return;
    }
#pragma clang loop unroll(disable)
#endif
    for (size_t i = 0; i < size; ++i) process(samples[i]);
    dc_state = state;
  };

  if (!(parameters.skip & ENGINE_SKIP_OUT)) {
    const float f1 = NoteToFrequency(24.0f + 84.0f * parameters.timbre);
    const float ratio = SemitonesToRatio(-24.0f + 48.0f * parameters.harmonics);
    const float carrier_bleed = parameters.harmonics < 0.5f
        ? 1.0f - 2.0f * parameters.harmonics
        : 0.0f;
    const float carrier_bleed_fixed = carrier_bleed * (2.0f - carrier_bleed);
    const float carrier_shape = 0.33f + (parameters.morph - 0.33f) *
        max(1.0f - f0 * 24.0f, 0.0f);
    grainlet_[0].RenderPair<true>(
        grainlet_[1], f0, f1, f1 * ratio,
        carrier_shape, carrier_bleed_fixed, out, aux, size);
    high_pass(out, dc_state_[0], size, g, gi);
    if (parameters.skip & ENGINE_SKIP_AUX) {
      return;
    }
  }

  const float cutoff = NoteToFrequency(root + 96.0f * parameters.timbre);
  z_oscillator_.Render(
      f0,
      cutoff,
      parameters.morph,
      parameters.harmonics,
      aux,
      size);
  high_pass(aux, dc_state_[1], size, g, gi);
}

}  // namespace plaits
