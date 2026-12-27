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
  steady = true;
  grainlet_[0].Init();
  grainlet_[1].Init();
  // vosim_oscillator_.Init();
  z_oscillator_.Init();
  dc_state_[0] = dc_state_[1] = 0.0f;
}

PLAITS_COLD_INIT_ATTR void GrainEngine::Reset() {
  
}

PLAITS_COMPACT void GrainEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float root = parameters.note;
  const float f0 = NoteToFrequency(root);
  
  // Both DC blockers use the same cutoff. Only their histories differ.
  const float g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(0.3f * f0);
  const float gi = stmlib::PositiveReciprocal(1.0f + g);
  // Preserve the low-pass rounding before subtraction. At low cutoffs the
  // equivalent high-pass recurrence accumulates error across many blocks.
  auto high_pass = [](float* samples, float& dc_state, size_t size,
                      float g, float gi)
      __attribute__((noinline)) {
    float state = dc_state;
    const auto filter = [&](size_t i) __attribute__((always_inline)) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      const float in = samples[i];
      const float lp = (g * in + state) * gi;
      const float hp = in - lp;
      state = g * hp + lp;
      samples[i] = hp;
    };
    // Runs are normally whole blocks.
    for (; size >= kBlockSize; size -= kBlockSize) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // filter() on one block, in the same order. Each input is loaded one
      // sample ahead, so that no multiplication waits for it.
      register float* p __asm__("r0") = samples;
      register float x0 __asm__("r7") = samples[0];
      register float s __asm__("r5") = state;
      register float x1 __asm__("r1");
      register float t __asm__("r6");
      register const float g_ __asm__("r3") = g;
      register const float gi_ __asm__("r4") = gi;
      __asm__ volatile(
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+4]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+0] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x0] = [%[p]+8]\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+4] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+12]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+8] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x0] = [%[p]+16]\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+12] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+20]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+16] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x0] = [%[p]+24]\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+20] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+28]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+24] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x0] = [%[p]+32]\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+28] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+36]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+32] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x0] = [%[p]+40]\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+36] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x0] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f) # %[x1] = [%[p]+44]\n"
          "%[t] = %[x0] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+40] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[t] = %[g] * %[x1] (f)\n"
          "%[s] = %[s] + %[t] (f)\n"
          "%[s] = %[gi] * %[s] (f)\n"
          "%[t] = %[x1] - %[s] (f)\n"
          "%[t] = %[g] * %[t] (f) # [%[p]+44] = %[t]\n"
          "%[s] = %[s] + %[t] (f)\n"
          : [s] "+r"(s), [x0] "+r"(x0), [x1] "=&r"(x1), [t] "=&r"(t)
          : [p] "r"(p), [g] "r"(g_), [gi] "r"(gi_)
          : "memory");
      state = s;
#else
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 0; i < kBlockSize; ++i) filter(i);
#endif
      samples += kBlockSize;
    }
    for (size_t i = 0; i < size; ++i) filter(i);
    dc_state = state;
  };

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
