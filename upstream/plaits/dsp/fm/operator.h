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
// FM Operator.

#ifndef PLAITS_DSP_FM_OPERATOR_H_
#define PLAITS_DSP_FM_OPERATOR_H_

#include <algorithm>

#include "plaits/dsp/oscillator/sine_oscillator.h"

#include "stmlib/dsp/dsp.h"

namespace plaits {

namespace fm {

struct Operator {
  enum ModulationSource {
    MODULATION_SOURCE_EXTERNAL = -2,
    MODULATION_SOURCE_NONE = -1,
    MODULATION_SOURCE_FEEDBACK = 0
  };

  inline void Reset() {
    phase = 0;
    amplitude = 0.0f;
  }
  
  uint32_t phase;
  float amplitude;
};

typedef void (*RenderFn)(
    Operator* ops,
    const float* f,
    const float* a,
    float* fb_state,
    int fb_amount,
    const float* modulation,
    float* out,
    size_t size,
    float scale);

// Keep the ordered-comparison behavior of std::min while ensuring this RAM
// callback does not need an out-of-range direct call to its XIP template body.
__attribute__((always_inline)) inline float MinLikeStd(float a, float b) {
  return b < a ? b : a;
}

// Per-operator run state as scalar members so the compiler keeps phase and
// amplitude in registers in the sample loop (the former local arrays stayed in
// memory on the device). Same operations in the same order as before.
struct OperatorRun {
  __attribute__((always_inline)) inline void Load(Operator* op, float f, float a, float scale) {
    frequency = static_cast<uint32_t>(MinLikeStd(f, 0.5f) * 4294967296.0f);
    phase = op->phase;
    amplitude = op->amplitude;
    amplitude_increment = (MinLikeStd(a, 4.0f) - amplitude) * scale;
  }
  __attribute__((always_inline)) inline void Store(Operator* op) const {
    op->phase = phase;
    op->amplitude = amplitude;
  }
  __attribute__((always_inline)) inline float Step(float pm, bool keep_phase_word) {
    phase += frequency;
    pm = SinePM(phase, pm, keep_phase_word) * amplitude;
    amplitude += amplitude_increment;
    return pm;
  }
  uint32_t frequency;
  uint32_t phase;
  float amplitude;
  float amplitude_increment;
};

template<int n, int modulation_source, bool additive>
#if defined(FM1_DEVICE)
__attribute__((section(".ram_audio.fm1_plaits")))
#endif
void RenderOperators(
    Operator* ops,
    const float* f,
    const float* a,
    float* fb_state,
    int fb_amount,
    const float* modulation,
    float* out,
    size_t size,
    float scale) {  // scale = 1.0f / float(size), computed once per block
  static_assert(n >= 1 && n <= 3, "RenderOperators supports 1 to 3 operators");
  float previous_0, previous_1;
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    previous_0 = fb_state[0];
    previous_1 = fb_state[1];
  }

  OperatorRun r0, r1, r2;
  // The 3-operator chain keeps its own divide: passing the value in costs it
  // five loop instructions per sample through register allocation.
  const float s = n == 3 ? 1.0f / float(size) : scale;
  r0.Load(&ops[0], f[0], a[0], s);
  if (n > 1) r1.Load(&ops[1], f[1], a[1], s);
  if (n > 2) r2.Load(&ops[2], f[2], a[2], s);
  
  const float fb_scale = fb_amount ? float(1 << fb_amount) / 512.0f : 0.0f;

  while (size--) {
    float pm = 0.0f;
    if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
      pm = (previous_0 + previous_1) * fb_scale;
    } else if (modulation_source == Operator::MODULATION_SOURCE_EXTERNAL) {
      pm = *modulation++;
    }
    pm = r0.Step(pm, modulation_source != Operator::MODULATION_SOURCE_NONE);
    if (modulation_source == 0) {
      previous_1 = previous_0;
      previous_0 = pm;
    }
    if (n > 1) {
      pm = r1.Step(pm, true);
      if (modulation_source == 1) {
        previous_1 = previous_0;
        previous_0 = pm;
      }
    }
    if (n > 2) {
      pm = r2.Step(pm, true);
      if (modulation_source == 2) {
        previous_1 = previous_0;
        previous_0 = pm;
      }
    }
    if (additive) {
      *out++ += pm;
    } else {
      *out++ = pm;
    }
  }
  
  r0.Store(&ops[0]);
  if (n > 1) r1.Store(&ops[1]);
  if (n > 2) r2.Store(&ops[2]);
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    fb_state[0] = previous_0;
    fb_state[1] = previous_1;
  }
}

}  // namespace fm
  
}  // namespace plaits

#endif  // PLAITS_DSP_FM_OPERATOR_H_
