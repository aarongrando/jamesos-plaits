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
// Renderer frequency inputs are already in phase words per sample on R3.
constexpr float kFrequencyScale = 4294967296.0f;
constexpr float kOperatorScale = 67108864.0f;
constexpr uint32_t kOperatorLimitBits = 0x4d800000u;  // 4 * 2^26
#else
constexpr float kFrequencyScale = 1.0f;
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

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST

// R3 can issue a short load or store beside an arithmetic instruction, but
// not a scaled indexed one. Form both table addresses first, and use the
// remaining work of an operator to cover all of its memory accesses. An
// address or a loaded word is never used by the next instruction. The
// compiler and the build's scheduler do not find this order by themselves.
//
// This is the same arithmetic as SinePhaseWord(x) * amplitude, followed
// by both ramps. x is a register holding the phase word, and n is the
// suffix of the operator's own registers.
#define FM1_R3_OPERATOR(x, n) \
    "%[y] = " x " >> 23\n\t" \
    "%[y] = %[y] << 2\n\t" \
    "%[s] = %[y] + %[slopes]\n\t" \
    "%[y] = %[y] + %[sines]\n\t" \
    "%[t] = " x " << 9\n\t" \
    "%[phase" n "] = %[phase" n "] + %[frequency" n "]  #\n\t" \
    "%[s] = [%[s]+0]\n\t" \
    "%[t] = utof(%[t])  #\n\t" \
    "%[y] = [%[y]+0]\n\t" \
    "%[s] = %[s] * %[t] (f)\n\t"
#define FM1_R3_ADVANCE(n) \
    "%[amplitude" n "] = %[amplitude" n "] + %[increment" n "] (f)"
// Convert a sample to a phase word, relative to the phase of an operator.
#define FM1_R3_MODULATE(x, n) \
    "%[t] = " x " + %[offset] (f)\n\t" \
    "%[t] = ftou(%[t]) (trunc)\n\t" \
    "%[t] = %[t] << 6\n\t" \
    "%[t] = %[t] + %[phase" n "]\n\t"
#define FM1_R3_INNER(n) \
    "%[y] = %[s] + %[y] (f)\n\t" \
    "%[y] = %[y] * %[amplitude" n "] (f)\n\t" \
    FM1_R3_ADVANCE(n) "\n\t"
#define FM1_R3_READ_MODULATION "  #\n\t%[t] = [%[modulation]++=4]"
// The last operator overwrites a bus, or adds to it. Keep its own output in
// f for feedback.
#define FM1_R3_WRITE(f, n, next) \
    "%[y] = %[s] + %[y] (f)\n\t" \
    f " = %[y] * %[amplitude" n "] (f)" next "\n\t" \
    FM1_R3_ADVANCE(n) "  #\n\t" \
    "[%[out]++=4] = " f
#define FM1_R3_MIX(f, n, next) \
    "%[y] = %[s] + %[y] (f)  #\n\t" \
    "%[t] = [%[out]+0]\n\t" \
    f " = %[y] * %[amplitude" n "] (f)\n\t" \
    "%[y] = %[t] + " f " (f)" next "\n\t" \
    FM1_R3_ADVANCE(n) "  #\n\t" \
    "[%[out]++=4] = %[y]"

struct OperatorRun {
  __attribute__((always_inline)) inline void Load(
      Operator* op, float f, float a, float scale, bool divide) {
    // Voice supplies a finite frequency here, already in phase words. Cap it
    // with one native minimum before converting to the phase increment.
    frequency = static_cast<uint32_t>(FiniteMin(f, 0.5f * kFrequencyScale));
    // Hold the phase of the next sample.
    phase = op->phase + frequency;
    amplitude = op->amplitude;
    // A finite envelope level compared to a nonzero limit has
    // the same minimum under both R3 and ordered C++ comparisons.
    const float delta = FiniteMin(a, 4.0f) * kOperatorScale - amplitude;
    amplitude_increment = divide ? delta / scale : delta * scale;
  }
  __attribute__((always_inline)) inline void Store(Operator* op) const {
    op->phase = phase - frequency;
    op->amplitude = amplitude;
  }
  __attribute__((always_inline)) inline uint32_t Modulate(float pm) const {
    return phase + (static_cast<uint32_t>(pm + 32.0f * kOperatorScale) << 6);
  }
  uint32_t frequency;
  uint32_t phase;
  float amplitude;
  float amplitude_increment;
};

#define FM1_R3_RUN(r, n) \
    [phase##n] "+&r"((r).phase), [amplitude##n] "+&r"((r).amplitude)
#define FM1_R3_STEP(r, n) \
    [frequency##n] "r"((r).frequency), \
    [increment##n] "r"((r).amplitude_increment)
#define FM1_R3_TABLES [slopes] "r"(fm1_sine_slopes), [sines] "r"(lut_sine)

// An operator which only modulates the next one of its chain.
__attribute__((always_inline)) inline float RenderInner(
    OperatorRun& r, uint32_t word) {
  float y;
  uint32_t s;
  __asm__(FM1_R3_OPERATOR("%[t]", "0") FM1_R3_INNER("0")
      : [t] "+&w"(word), [y] "=&w"(y), [s] "=&w"(s), FM1_R3_RUN(r, 0)
      : FM1_R3_STEP(r, 0), FM1_R3_TABLES : "memory", "cc");
  return y;
}

// One sample of a feedback operator, given its phase word.
template<bool additive>
__attribute__((always_inline)) inline void RenderFeedback(
    OperatorRun& r, uint32_t word, float*& out, float& feedback) {
  float y;
  uint32_t s;
  if (additive) {
    __asm__(FM1_R3_OPERATOR("%[t]", "0") FM1_R3_MIX("%[f]", "0", "")
        : [t] "+&w"(word), [y] "=&w"(y), [s] "=&w"(s), [f] "=&r"(feedback),
          [out] "+&w"(out), FM1_R3_RUN(r, 0)
        : FM1_R3_STEP(r, 0), FM1_R3_TABLES : "memory", "cc");
  } else {
    __asm__(FM1_R3_OPERATOR("%[t]", "0") FM1_R3_WRITE("%[f]", "0", "")
        : [t] "+&w"(word), [y] "=&w"(y), [s] "=&w"(s), [f] "=&w"(feedback),
          [out] "+&w"(out), FM1_R3_RUN(r, 0)
        : FM1_R3_STEP(r, 0), FM1_R3_TABLES : "memory", "cc");
  }
}

// One sample without feedback. With an external modulation, t holds its
// next sample on entry and on return.
template<int n, bool external, bool additive>
__attribute__((always_inline)) inline void RenderForward(
    OperatorRun& r0, OperatorRun& r1, float offset, float& t,
    const float*& modulation, float*& out) {
  static_assert(n == 1 || additive, "cascades add to their output");
  float y;
  uint32_t s;
  if (n == 1 && external && additive) {
    __asm__(FM1_R3_MODULATE("%[t]", "0") FM1_R3_OPERATOR("%[t]", "0")
            FM1_R3_MIX("%[y]", "0", FM1_R3_READ_MODULATION)
        : [t] "+&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          [modulation] "+&w"(modulation), FM1_R3_RUN(r0, 0)
        : FM1_R3_STEP(r0, 0), FM1_R3_TABLES, [offset] "r"(offset)
        : "memory", "cc");
  } else if (n == 1 && external) {
    __asm__(FM1_R3_MODULATE("%[t]", "0") FM1_R3_OPERATOR("%[t]", "0")
            FM1_R3_WRITE("%[y]", "0", FM1_R3_READ_MODULATION)
        : [t] "+&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          [modulation] "+&w"(modulation), FM1_R3_RUN(r0, 0)
        : FM1_R3_STEP(r0, 0), FM1_R3_TABLES, [offset] "r"(offset)
        : "memory", "cc");
  } else if (n == 1 && additive) {
    __asm__(FM1_R3_OPERATOR("%[phase0]", "0") FM1_R3_MIX("%[y]", "0", "")
        : [t] "=&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          FM1_R3_RUN(r0, 0)
        : FM1_R3_STEP(r0, 0), FM1_R3_TABLES : "memory", "cc");
  } else if (n == 1) {
    __asm__(FM1_R3_OPERATOR("%[phase0]", "0") FM1_R3_WRITE("%[y]", "0", "")
        : [t] "=&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          FM1_R3_RUN(r0, 0)
        : FM1_R3_STEP(r0, 0), FM1_R3_TABLES : "memory", "cc");
  } else if (external) {
    __asm__(FM1_R3_MODULATE("%[t]", "0") FM1_R3_OPERATOR("%[t]", "0")
            FM1_R3_INNER("0")
            FM1_R3_MODULATE("%[y]", "1") FM1_R3_OPERATOR("%[t]", "1")
            FM1_R3_MIX("%[y]", "1", FM1_R3_READ_MODULATION)
        : [t] "+&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          [modulation] "+&w"(modulation), FM1_R3_RUN(r0, 0), FM1_R3_RUN(r1, 1)
        : FM1_R3_STEP(r0, 0), FM1_R3_STEP(r1, 1), FM1_R3_TABLES,
          [offset] "r"(offset)
        : "memory", "cc");
  } else {
    __asm__(FM1_R3_OPERATOR("%[phase0]", "0") FM1_R3_INNER("0")
            FM1_R3_MODULATE("%[y]", "1") FM1_R3_OPERATOR("%[t]", "1")
            FM1_R3_MIX("%[y]", "1", "")
        : [t] "=&w"(t), [y] "=&w"(y), [s] "=&w"(s), [out] "+&w"(out),
          FM1_R3_RUN(r0, 0), FM1_R3_RUN(r1, 1)
        : FM1_R3_STEP(r0, 0), FM1_R3_STEP(r1, 1), FM1_R3_TABLES,
          [offset] "r"(offset)
        : "memory", "cc");
  }
}

// SixOpEngine supplies two staggered halves. Standalone calls can also
// have an odd number of samples.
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
  constexpr bool feedback = modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK;
  constexpr bool external = modulation_source == Operator::MODULATION_SOURCE_EXTERNAL;

  OperatorRun r0, r1, r2;
  if (__builtin_expect(!size, 0)) return;
  // The feedback paths across operators share a reciprocal. All others
  // compute each ramp with one division. Preserve both roundings.
  constexpr bool divide = n == 1 || !feedback;
  const float s = divide ? float(size) : 1.0f / float(size);
  r0.Load(&ops[0], f[0], a[0], s, divide);
  if (n > 1) r1.Load(&ops[1], f[1], a[1], s, divide);
  if (n > 2) r2.Load(&ops[2], f[2], a[2], s, divide);

  // The feedback index is (older + newer) * 2^(depth - 9), offset by 2^31
  // before its conversion to a phase word. Divide everything by the exact
  // power of two: the sum rounds identically with an offset of
  // 2^(40 - depth), and needs no multiplication. For a depth of 0, the
  // offset is large enough to absorb any feedback.
  float older = 0.0f, newer = 0.0f, offset = 32.0f * kOperatorScale;
  if (feedback) {
    newer = fb_state[0];
    older = fb_state[1];
    const uint32_t offset_bits = fb_amount
        ? (167u - static_cast<uint32_t>(fb_amount)) << 23 : 0x7f000000u;
    __builtin_memcpy(&offset, &offset_bits, sizeof offset);
  }
  // Settle on one register for the offset ahead of the loop's entry points.
  if (!feedback && (external || n > 1)) __asm__("" : "+r"(offset));
  // Each group loads its own first modulation sample.
  float next = 0.0f;

  const auto render_sample = [&](float& oldest) __attribute__((always_inline)) {
    if (!feedback) {
      RenderForward<feedback ? 1 : n, external, additive>(
          r0, r1, offset, next, modulation, out);
      return;
    }
    float sum = older + newer;
    __asm__("" : "+r"(sum));
    const float shifted = sum + offset;
    // The result is in the octave of the offset, or in the one below if
    // the sum is negative. Shift the mantissa to its place in the phase
    // word. The exponent only contributes whole cycles, which drop out.
    uint32_t word;
    int32_t shift;
    __builtin_memcpy(&word, &shifted, sizeof word);
    __builtin_memcpy(&shift, &sum, sizeof shift);
    shift = (shift >> 31) + 14;
    __asm__("" : "+r"(shift));
    word = r0.phase + (word << shift);
    if (n > 1) word = r1.Modulate(RenderInner(r0, word));
    if (n > 2) word = r2.Modulate(RenderInner(r1, word));
    // Overwrite the older feedback sample to avoid moving the other one.
    RenderFeedback<additive>(n > 2 ? r2 : n > 1 ? r1 : r0, word, out, oldest);
  };
  float* const end = out + size;
  if (n > 1 && feedback) {
    do {
      render_sample(older);
      const float last = older;
      older = newer;
      newer = last;
    } while (out != end);
  } else {
    // The usual 24 samples fill three groups of eight. Enter the first
    // group part way through when the sample count is not a multiple.
    constexpr bool wide = !feedback;
    const size_t partial = size & (wide ? 7 : 3);
    if (__builtin_expect(partial != 0, 0)) {
      if (external) next = *modulation++;
      // The two feedback slots alternate. Start in the other slot if
      // there is an unpaired sample at the start of the block.
      if (feedback && (partial & 1)) {
        const float tmp = older;
        older = newer;
        newer = tmp;
      }
      // A byte table cannot reach the last samples of a two-operator
      // group on older R3 compilers. Branch by bits for the short prefix.
      if (wide && (partial & 4)) {
        if (partial & 2) {
          if (partial & 1) goto last_7;
          goto last_6;
        }
        if (partial & 1) goto last_5;
        goto last_4;
      }
      if (partial & 2) {
        if (partial & 1) goto last_3;
        goto last_2;
      }
      goto last_1;
    }
    do {
      if (wide) {
        if (external) next = *modulation++;
        render_sample(older);
      last_7:
        render_sample(newer);
      last_6:
        render_sample(older);
      last_5:
        render_sample(newer);
      }
    last_4:
      render_sample(older);
    last_3:
      render_sample(newer);
    last_2:
      render_sample(older);
    last_1:
      // The assembly prefetches one word on every sample. Re-read this
      // group's last word instead of reading past an unpadded input.
      if (external) --modulation;
      render_sample(newer);
    } while (out != end);
  }
  r0.Store(&ops[0]);
  if (n > 1) r1.Store(&ops[1]);
  if (n > 2) r2.Store(&ops[2]);
  if (feedback) {
    fb_state[0] = newer;
    fb_state[1] = older;
  }
}

#undef FM1_R3_OPERATOR
#undef FM1_R3_ADVANCE
#undef FM1_R3_MODULATE
#undef FM1_R3_INNER
#undef FM1_R3_READ_MODULATION
#undef FM1_R3_WRITE
#undef FM1_R3_MIX
#undef FM1_R3_RUN
#undef FM1_R3_STEP
#undef FM1_R3_TABLES

#else

// Per-operator run state as scalar members so the compiler keeps phase and
// amplitude in registers in the sample loop (the former local arrays stayed in
// memory on the device). Same operations in the same order as before.
struct OperatorRun {
  __attribute__((always_inline)) inline void Load(
      Operator* op, float f, float a, float scale, bool divide = false) {
    // Voice supplies a finite frequency here. R3 can cap it with
    // one native minimum before converting to the phase increment.
    frequency = static_cast<uint32_t>(
        FiniteMin(f, 0.5f * kFrequencyScale) * (4294967296.0f / kFrequencyScale));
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
  // The usual 24 samples fill three groups of eight. Keep the feedback
  // renderers at four to limit audio RAM usage. For a short first group,
  // enter the same loop with just the remainder left to render.
  if (paired && size) {
    float* const end = out + size;
    constexpr bool wide = modulation_source < 0;
    if (__builtin_expect((size & (wide ? 7 : 3)) != 0, 0)) {
      if (wide && (size & 4)) {
        if ((size & 3) == 1) goto last_5;
        if (size & 1) goto last_7;
        if (size & 2) goto last_6;
        goto last_4;
      }
      if ((size & 3) == 1) goto last_1;
      if (size & 1) goto last_3;
      goto last_2;
    }
    do {
      if (wide) {
        render_sample(true);
      last_7:
        render_sample(true);
      last_6:
        render_sample(true);
      last_5:
        render_sample(true);
      }
    last_4:
      render_sample(true);
    last_3:
      render_sample(true);
    last_2:
      render_sample(true);
    last_1:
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

#endif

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
__attribute__((always_inline)) inline bool TryRenderFeedbackZero(
    Operator* op, const float* f, const float* a,
    float* feedback, float* out, size_t size) {
  constexpr float limit = 0.5f * kFrequencyScale;
  uint32_t frequency_bits, limit_bits;
  __builtin_memcpy(&limit_bits, &limit, sizeof limit_bits);
  __builtin_memcpy(&frequency_bits, f, sizeof frequency_bits);
  if (size != 24u || frequency_bits > limit_bits ||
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
