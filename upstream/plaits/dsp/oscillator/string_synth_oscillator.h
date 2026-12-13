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
// A mixture of 7 sawtooth and square waveforms in the style of divide-down
// organs:
//
// [0]     [1]        [2]     [3]        [4]     [5]        [6]
// Saw 8', Square 8', Saw 4', Square 4', Saw 2', Square 2', Saw 1'
//
// Internally, this renders 4 band-limited sawtooths, from 8' to 1' from a
// single phase counter. The square waveforms are obtained by algebraic
// manipulations on the sawtooths, using the identity:
// Square 16' = 2 Sawtooth 16' - Sawtooth 8'

#ifndef PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#define STRING_SYNTH_ORDER(x) __asm__("" : "+r"(x))

namespace plaits {

class StringSynthOscillator {
 public:
  StringSynthOscillator() { }
  ~StringSynthOscillator() { }
  
  inline void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    
    frequency_ = 0.001f;
    saw_8_gain_ = 0.0f;
    saw_4_gain_ = 0.0f;
    saw_2_gain_ = 0.0f;
    saw_1_gain_ = 0.0f;
  }
  
  // The notes share a registration but have different gains. Shifting
  // by octaves slides the lower three coefficients down the array. The
  // last saw has no paired square above it, so save its three possible
  // shifted coefficients separately.
  struct Drawbars {
    float saw[4];
    float top[3];

    inline void Set(const float* registration) {
      top[0] = registration[4] - registration[3];
      top[1] = registration[2] - registration[1];
      top[2] = registration[0];
      saw[0] = (registration[0] + 2.0f * registration[1]);
      saw[1] = (registration[2] - registration[1] + 2.0f * registration[3]);
      saw[2] = (registration[4] - registration[3] + 2.0f * registration[5]);
      saw[3] = (registration[6] - registration[5]);
    }

    __attribute__((noinline)) void Interpolate(
        float index, const float table[][6]) {
      MAKE_INTEGRAL_FRACTIONAL(index);
      float registration[7];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
      for (int i = 0; i < 6; ++i) {
        float a = table[index_integral][i];
        float b = table[index_integral + 1][i];
        registration[i] = a + (b - a) * index_fractional;
      }
      registration[6] = 0.0f;
      Set(registration);
    }
  };

  inline void Render(
      float frequency,
      const float* registration,
      float gain,
      float* out,
      size_t size) {
    Drawbars drawbars;
    drawbars.Set(registration);
    RenderPrepared(frequency, &drawbars, gain, out, size);
  }

  // RenderPrepared returns true when one rounded advance leaves every
  // ramp unchanged. For identical targets and length the ramps will stay
  // fixed, but the phase, BLEP and delayed sample must still advance.
  __attribute__((noinline)) inline void RenderSettled(float* out, size_t size) {
    static constexpr Drawbars unused = {};
    Run<true>(0.0f, &unused, 0.0f, out, size);
  }

  __attribute__((noinline)) inline bool RenderPrepared(
      float frequency, const Drawbars* drawbars, float gain,
      float* out, size_t size) {
    return Run<false>(frequency, drawbars, gain, out, size);
  }

 private:
  // Keep each gain's current value and increment visible to the
  // R3 oscillator. The first rounded addition also detects a fixed ramp.
  struct DrawbarRamp {
    DrawbarRamp(float* state, float target, size_t size)
        : dest(state), current(*state),
          step((target - *state) / static_cast<float>(size)) { }
    ~DrawbarRamp() { *dest = current; }
    float Next() { return current += step; }
    float subsample(float t) const { return current + step * t; }
    float* dest;
    float current;
    float step;
  };

  template<bool settled>
  __attribute__((always_inline)) inline bool Run(
      float frequency,
      const Drawbars* drawbars,
      float gain,
      float* out,
      size_t size) {
    frequency *= 8.0f;
    
    // Deal with very high frequencies by shifting everything 1 or 2 octave
    // down: Instead of playing the 1st harmonic of a 8kHz wave, we play the
    // second harmonic of a 4kHz wave.
    size_t shift = 0;
    while (__builtin_expect(frequency > 0.5f, 0)) {
      shift += 2;
      frequency *= 0.5f;
    }
    // Frequency is just too high.
    if (shift >= 8) {
      return false;
    }
    
    Drawbars shifted;
    if (shift) {
      shifted.saw[0] = 0.0f;
      shifted.saw[1] = shifted.saw[2] = 0.0f;
      if (shift == 2) {
        shifted.saw[1] = drawbars->saw[0];
        shifted.saw[2] = drawbars->saw[1];
      } else if (shift == 4) {
        shifted.saw[2] = drawbars->saw[0];
      }
      shifted.saw[3] = drawbars->top[(shift >> 1) - 1];
      drawbars = &shifted;
    }

    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    // The gain state is kept pre-scaled by powers of two (saw_8 * 0.25,
    // saw_4 * 0.5, saw_2 * 1, saw_1 * 2) so that the per-sample multiplications
    // by 0.125, 0.25, 0.5 and the final 2.0 vanish. Scaling by a power of two
    // commutes exactly with every rounded operation below (no change in output
    // bits), including the interpolation increments.
    DrawbarRamp saw_8_gain_modulation(
        &saw_8_gain_,
        drawbars->saw[0] * gain * 0.25f,
        size);
    DrawbarRamp saw_4_gain_modulation(
        &saw_4_gain_,
        drawbars->saw[1] * gain * 0.5f,
        size);
    DrawbarRamp saw_2_gain_modulation(
        &saw_2_gain_,
        drawbars->saw[2] * gain,
        size);
    DrawbarRamp saw_1_gain_modulation(
        &saw_1_gain_,
        drawbars->saw[3] * gain * 2.0f,
        size);
    
    float phase = phase_;
    float next_sample = next_sample_;
    // The wrapped phase already contains the current segment.
    int segment = static_cast<int>(phase);
    const Centers* centers = CenterTable();
    const Centers* center = &centers[segment];
    // A rounded step that leaves its input unchanged remains fixed for
    // the rest of the block. Keep advancing the phase and edge state.
    const float start_frequency = frequency_;
    const float start_saw_8_gain = saw_8_gain_;
    const float start_saw_4_gain = saw_4_gain_;
    const float start_saw_2_gain = saw_2_gain_;
    const float start_saw_1_gain = saw_1_gain_;
    const auto render = [&](bool fixed, bool forward)
        __attribute__((always_inline)) {
      // A settled pitch advances by at most half a cycle (plus rounding).
      // At an edge the next segment is therefore always the adjacent one.
      float end = float(segment + 1);
      // Fixed gains leave room to keep the segment midpoints in
      // registers until the next edge.
      Centers held = fixed ? *center : Centers{};
      const auto mix = [&](float sample) __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Combine the store and pointer advance. No separate count is
        // needed when the updated pointer is also the loop condition.
        if (fixed) {
          *out++ += sample;
          return;
        }
        const float value = *out + sample;
        __asm__ volatile("[%0++=4] = %1"
                         : "+w"(out) : "w"(value) : "memory", "cc");
#else
        *out++ += sample;
#endif
      };
      const auto advance = [&]() __attribute__((always_inline)) {
        float this_sample = next_sample;
        next_sample = 0.0f;

        const float frequency = fixed ? start_frequency : fm.Next();
        phase += frequency;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // On an interior step the segment stays fixed and there is no BLEP.
        // Interleave the gain advances with midpoint loads so the arithmetic
        // can proceed before the loaded value becomes available.
        if (forward && !fixed && __builtin_expect(phase < end, 1)) {
          static_assert(__builtin_offsetof(Centers, saw_4) == 0 &&
                        __builtin_offsetof(Centers, saw_2) == 4 &&
                        __builtin_offsetof(Centers, saw_1) == 8 &&
                        __builtin_offsetof(Centers, saw_8) == 12,
                        "R3 midpoint offsets");
          // The operands advance in place. R3 snapshots both packet
          // slots before writing either result. Keep the original
          // saw sum in 8, 4, 2, 1 order and add the delayed output first.
          float scratch;
          __asm__ volatile(
              "%0 = [%2+0]\n"
              "%3 = %3 + %9 (f)\n"
              "%1 = %0 + %1 (f) #\n"
              "%0 = [%7+12]\n"
              "%0 = %8 - %0 (f) #\n"
              "[%2++=4] = %1\n"
              "%0 = %0 * %3 (f) #\n"
              "%1 = [%7+0]\n"
              "%4 = %4 + %10 (f)\n"
              "%1 = %8 - %1 (f)\n"
              "%1 = %1 * %4 (f)\n"
              "%0 = %0 + %1 (f) #\n"
              "%1 = [%7+4]\n"
              "%5 = %5 + %11 (f)\n"
              "%1 = %8 - %1 (f)\n"
              "%1 = %1 * %5 (f)\n"
              "%0 = %0 + %1 (f) #\n"
              "%1 = [%7+8]\n"
              "%6 = %6 + %12 (f)\n"
              "%1 = %8 - %1 (f)\n"
              "%1 = %1 * %6 (f)\n"
              "%1 = %0 + %1 (f)"
              : "=&w"(scratch), "+&w"(this_sample), "+&w"(out),
                "+&r"(saw_8_gain_modulation.current),
                "+&r"(saw_4_gain_modulation.current),
                "+&r"(saw_2_gain_modulation.current),
                "+&r"(saw_1_gain_modulation.current)
              : "w"(center), "r"(phase),
                "r"(saw_8_gain_modulation.step),
                "r"(saw_4_gain_modulation.step),
                "r"(saw_2_gain_modulation.step),
                "r"(saw_1_gain_modulation.step)
              : "memory", "cc");
          next_sample = this_sample;
          return;
        }
#endif
        const float saw_8_gain =
            fixed ? start_saw_8_gain : saw_8_gain_modulation.Next();
        const float saw_4_gain =
            fixed ? start_saw_4_gain : saw_4_gain_modulation.Next();
        const float saw_2_gain =
            fixed ? start_saw_2_gain : saw_2_gain_modulation.Next();
        const float saw_1_gain =
            fixed ? start_saw_1_gain : saw_1_gain_modulation.Next();

        int next_segment = segment + 1;
        // Between edges the previous sample has no BLEP correction.
        // Store it early to free a register for the four gain ramps.
        if (__builtin_expect(
                forward ? phase < end : static_cast<int>(phase) == segment, 1)) {
          const Centers& row = fixed ? held : *center;
          mix(this_sample);
          next_sample = (phase - row.saw_8) * saw_8_gain;
          next_sample += (phase - row.saw_4) * saw_4_gain;
          STRING_SYNTH_ORDER(next_sample);
          next_sample += (phase - row.saw_2) * saw_2_gain;
          if (forward) STRING_SYNTH_ORDER(next_sample);
          next_sample += (phase - row.saw_1) * saw_1_gain;
          return;
        }
        {
          if (!fixed) next_segment = static_cast<int>(phase);
          // Discontinuity, in the doubled (scaled) domain.
          float discontinuity = 0.0f;
          // On odd edges only the top octave changes. Every fourth
          // edge also affects the 4-foot saw, every eighth the 8-foot.
          if ((next_segment & 1) == 0) {
            if ((next_segment & 3) == 0) {
              if (__builtin_expect(next_segment == 8, 0)) {
                phase -= 8.0f;
                next_segment -= 8;
                discontinuity -= saw_8_gain * 8.0f;
              }
              discontinuity -= saw_4_gain * 4.0f;
            }
            discontinuity -= saw_2_gain * 2.0f;
          }
          discontinuity -= saw_1_gain;
          // Apply the BLEP before scaling by a decaying edge. Moving
          // the factor of 0.5 onto a subnormal gain changes its rounding.
          if (discontinuity != 0.0f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
            float fraction = phase - static_cast<float>(next_segment);
            float t = fraction / frequency;
            this_sample += stmlib::ThisBlepSample(t) * discontinuity;
            next_sample += stmlib::NextBlepSample(t) * discontinuity;
          }
          segment = next_segment;
          end = float(segment + 1);
          center = &centers[segment];
          if (fixed) held = *center;
        }

        next_sample += (phase - center->saw_8) * saw_8_gain;
        next_sample += (phase - center->saw_4) * saw_4_gain;
        // Pin the grouping the unscaled code was compiled to under relaxed FP.
        STRING_SYNTH_ORDER(next_sample);
        next_sample += (phase - center->saw_2) * saw_2_gain;
        next_sample += (phase - center->saw_1) * saw_1_gain;
        mix(this_sample);
      };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Compare the post-incremented output pointer once per group.
      // Each advance still handles its own segment test and BLEP.
      if (forward && !fixed) {
        const float* stop = out + size;
        while (out != stop) {
          advance();
          advance();
          advance();
          advance();
        }
        return;
      }
#endif
      const float* stop = out + size;
      while (out != stop) advance();
    };
    const bool steady =
        __builtin_expect(fm.subsample(1.0f) == frequency_, 0) &&
        saw_8_gain_modulation.subsample(1.0f) == saw_8_gain_ &&
        saw_4_gain_modulation.subsample(1.0f) == saw_4_gain_ &&
        saw_2_gain_modulation.subsample(1.0f) == saw_2_gain_ &&
        saw_1_gain_modulation.subsample(1.0f) == saw_1_gain_;
    if (settled || __builtin_expect(steady, 0)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Reserve this shortcut for RenderSettled. A newly steady voice
      // still uses the fixed-gain loop below on its first block.
      // No BLEP or midpoint change is needed before the next segment.
      // The margin covers rounding of the bound and twelve phase advances.
      if (settled && size == 12 && start_frequency >= 0.0f &&
          phase + start_frequency * 12.0f + 0.0001f < float(segment + 1)) {
#pragma clang loop unroll_count(2)
        for (int i = 0; i < 12; ++i) {
#pragma clang fp reassociate(off)
          phase += start_frequency;
          *out++ += next_sample;
          next_sample = (phase - center->saw_8) * start_saw_8_gain;
          next_sample += (phase - center->saw_4) * start_saw_4_gain;
          STRING_SYNTH_ORDER(next_sample);
          next_sample += (phase - center->saw_2) * start_saw_2_gain;
          next_sample += (phase - center->saw_1) * start_saw_1_gain;
        }
        next_sample_ = next_sample;
        phase_ = phase;
        return true;
      }
#endif
      render(true, true);
    } else {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // A rising nonnegative ramp stays nonnegative. For a falling ramp,
      // over at most 24 steps from at most 1, the sum of rounding errors
      // in the increment and all the additions is below 2^-18. In both
      // cases only crossing the upper boundary can change the segment.
      // Unsigned bits through 0x3f800000 encode the interval +0..1.
      // Use the general segment check for negative zero or a partial group.
      if (size <= 24 && size % 4 == 0 && frequency >= 1.0f / 262144.0f &&
          __builtin_bit_cast(uint32_t, start_frequency) <= 0x3f800000u) {
        render(false, true);
      } else
#endif
      {
        render(false, false);
      }
    }
    next_sample_ = next_sample;
    phase_ = phase;
    return settled || steady;
  }
 
  struct Centers { float saw_4, saw_2, saw_1, saw_8; };
  static inline const Centers* CenterTable() {
    // For segment i the three saw midpoints are (i & 4) + 2,
    // (i & 6) + 1 and i + 0.5. These half-integers are exact and
    // using a single index frees registers for the five interpolators.
    // Store the common 8-foot center too. Four floats make each row
    // addressable by a shift, with all midpoints at fixed offsets.
    static constexpr Centers centers[8] = {
      { 2, 1, 0.5f, 4.0f }, { 2, 1, 1.5f, 4.0f },
      { 2, 3, 2.5f, 4.0f }, { 2, 3, 3.5f, 4.0f },
      { 6, 5, 4.5f, 4.0f }, { 6, 5, 5.5f, 4.0f },
      { 6, 7, 6.5f, 4.0f }, { 6, 7, 7.5f, 4.0f }
    };
    return centers;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;

  // For interpolation of parameters.
  float frequency_;
  float saw_8_gain_;
  float saw_4_gain_;
  float saw_2_gain_;
  float saw_1_gain_;

  DISALLOW_COPY_AND_ASSIGN(StringSynthOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
