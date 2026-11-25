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
    size_t size);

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
    size_t size) {
  static_assert(n >= 1 && n <= 3, "RenderOperators supports 1 to 3 operators");
  float previous_0, previous_1;
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    previous_0 = fb_state[0];
    previous_1 = fb_state[1];
  }

  OperatorRun r0, r1, r2;
  const float s = 1.0f / float(size);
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

#ifndef FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
#define FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH 0
#endif
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
/* This helper is valid only for the SixOp engine's internally allocated,
 * disjoint operator/output/state buffers and its overwrite renderer.
 * Unusual block sizes and states take the original callback. */
inline bool FeedbackZeroMagnitudeAtMost(float value, uint32_t limit) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof bits);
  return (bits & 0x7fffffffu) <= limit;
}
inline bool TryRenderFeedbackZero(Operator* op, const float* f, const float* a,
                                  float* feedback, float* out, size_t size) {
  uint32_t frequency_bits;
  __builtin_memcpy(&frequency_bits, f, sizeof frequency_bits);
  if (size != 24u || frequency_bits > 0x3f000000u ||
      !FeedbackZeroMagnitudeAtMost(feedback[0], 0x40800000u) ||
      !FeedbackZeroMagnitudeAtMost(feedback[1], 0x40800000u) ||
      !FeedbackZeroMagnitudeAtMost(op->amplitude, 0x40800000u) ||
      !FeedbackZeroMagnitudeAtMost(*a, 0x40800000u)) return false;
  /* This call crosses the target XIP/RAM boundary; a volatile function
   * pointer forces an absolute indirect call on PI32V2. */
  RenderFn volatile no_mod = &RenderOperators<1, Operator::MODULATION_SOURCE_NONE, false>;
  no_mod(op, f, a, feedback, 0, NULL, out, size);
  /* This is the unadded pm value, exactly what the feedback renderer saves. */
  feedback[0] = out[size - 1u];
  feedback[1] = out[size - 2u];
  return true;
}
#endif

}  // namespace fm
  
}  // namespace plaits

#endif  // PLAITS_DSP_FM_OPERATOR_H_
