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

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#include "stmlib/dsp/dsp.h"

namespace plaits {

namespace fm {

// In the R3 six-op engine the bus, accumulator and feedback samples carry
// the phase-modulation scale (2^32 / 64). Moving this exact power of two
// to the block-rate amplitude ramp removes a multiply from every external
// modulation input. SixOpEngine removes the scale at the final clipper.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
constexpr float kOperatorScale = 67108864.0f;
constexpr uint32_t kOperatorLimitBits = 0x4d800000u;  // 4 * 2^26
#else
constexpr float kOperatorScale = 1.0f;
constexpr uint32_t kOperatorLimitBits = 0x40800000u;  // 4
#endif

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

// Per-operator run state as scalar members so the compiler keeps phase and
// amplitude in registers in the sample loop (the former local arrays stayed in
// memory on the device). Same operations in the same order as before.
struct OperatorRun {
  __attribute__((always_inline)) inline void Load(
      Operator* op, float f, float a, float scale, bool divide = false) {
    // Voice supplies a finite frequency here. R3 can cap it with
    // one native minimum before converting to the phase increment.
    frequency = static_cast<uint32_t>(FiniteMin(f, 0.5f) * 4294967296.0f);
    phase = op->phase;
    amplitude = op->amplitude;
    // A finite envelope level compared to a nonzero limit has
    // the same minimum under both R3 and ordered C++ comparisons.
    const float delta = FiniteMin(a, 4.0f) * kOperatorScale - amplitude;
    amplitude_increment = divide ? delta / scale : delta * scale;
  }
  __attribute__((always_inline)) inline void Store(Operator* op) const {
    op->phase = phase;
    op->amplitude = amplitude;
  }
  __attribute__((always_inline)) inline float Step(float pm, bool keep_phase_word) {
    phase += frequency;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t p = phase + (static_cast<uint32_t>(pm + 32.0f * kOperatorScale) << 6);
    if (keep_phase_word) __asm__("" : "+r"(p));
    // Give the R3 register allocator the interpolated sample before
    // multiplying by the ramp. This limits spills in the cascades.
    const float sample = SinePhaseWord(p);
    __asm__("" : : "r"(sample));
    pm = sample * amplitude;
#else
    pm = SinePM(phase, pm, keep_phase_word) * amplitude;
#endif
    {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      amplitude += amplitude_increment;
    }
    return pm;
  }
  uint32_t frequency;
  uint32_t phase;
  float amplitude;
  float amplitude_increment;
};

template<int n, int modulation_source, bool additive>
__attribute__((always_inline)) inline void RenderOperatorBlock(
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
  // Single-operator R3 calls compute their ramp with one division.
  // When fusing two of them, preserve that rounding for each operator.
  // The existing multi-operator feedback paths share a reciprocal.
  constexpr bool cascade = n == 2 && modulation_source < 0;
  const float s = cascade ? float(size) : 1.0f / float(size);
  r0.Load(&ops[0], f[0], a[0], s, cascade);
  if (n > 1) r1.Load(&ops[1], f[1], a[1], s, cascade);
  if (n > 2) r2.Load(&ops[2], f[2], a[2], s);
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // DX feedback depth is 0 (off) or 1..7. For a nonzero depth,
  // (1 << depth) / 512 is exactly 2^(depth - 9).
  const uint32_t scale_bits = fb_amount
      ? (118u + static_cast<uint32_t>(fb_amount)) << 23 : 0u;
  float fb_scale;
  __builtin_memcpy(&fb_scale, &scale_bits, sizeof fb_scale);
  constexpr bool paired = n == 1 || cascade;
#else
  const float fb_scale = fb_amount ? float(1 << fb_amount) / 512.0f : 0.0f;
  constexpr bool paired = false;
#endif
  auto render_sample = [&](bool first) __attribute__((always_inline)) {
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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (paired && first) {
      // Keep one running phase and post-incremented pointers instead
      // of parallel induction variables that spill the R3 registers.
      __asm__("" : "+r"(r0.phase));
      __asm__("" : "+r"(out));
      if (modulation_source == Operator::MODULATION_SOURCE_EXTERNAL) {
        __asm__("" : "+r"(modulation));
      }
    }
#endif
  };
  // Group the single operators in audio RAM and the unmodulated
  // cascade in fours. Keep the externally modulated cascade compact
  // to limit instruction fetches when a patch first needs it.
  constexpr bool grouped = paired &&
      (n == 1 || modulation_source == Operator::MODULATION_SOURCE_NONE);
  if (grouped && size) {
    float* const end = out + size;
    switch (size % 4) {
      case 1: goto sample_3;
      case 2: goto sample_2;
      case 3: goto sample_1;
    }
    do {
      render_sample(true);
    sample_1:
      render_sample(true);
    sample_2:
      render_sample(true);
    sample_3:
      render_sample(false);
    } while (out != end);
  } else if (paired && size) {
    // Enter halfway through the first pair for odd lengths. Sharing
    // this body fits the existing renderers in audio RAM and leaves one
    // loop branch per pair, including for in-place modulation.
    // Both entries write exactly one sample. Compare the advanced output
    // pointer to the end, saving a separate countdown for each pair.
    float* const end = out + size;
    if (size & 1) goto last;
    do {
      render_sample(true);
    last:
      render_sample(false);
    } while (out != end);
  } else {
    while (size--) render_sample(false);
  }
  r0.Store(&ops[0]);
  if (n > 1) r1.Store(&ops[1]);
  if (n > 2) r2.Store(&ops[2]);
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    fb_state[0] = previous_0;
    fb_state[1] = previous_1;
  }
}

// Keep the original eight callbacks in audio RAM. The optional
// feedforward cascades use the same body directly from flash.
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
  RenderOperatorBlock<n, modulation_source, additive>(
      ops, f, a, fb_state, fb_amount, modulation, out, size);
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
      !FeedbackZeroMagnitudeAtMost(feedback[0], kOperatorLimitBits) ||
      !FeedbackZeroMagnitudeAtMost(feedback[1], kOperatorLimitBits) ||
      !FeedbackZeroMagnitudeAtMost(op->amplitude, kOperatorLimitBits) ||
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
