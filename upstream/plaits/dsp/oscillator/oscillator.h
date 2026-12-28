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
// Single waveform oscillator. Can optionally do audio-rate linear FM, with
// through-zero capabilities (negative frequencies).

#ifndef PLAITS_DSP_OSCILLATOR_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits_config.h"
#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/linear_run.h"

namespace plaits {

enum OscillatorShape {
  OSCILLATOR_SHAPE_IMPULSE_TRAIN,
  OSCILLATOR_SHAPE_SAW,
  OSCILLATOR_SHAPE_TRIANGLE,
  OSCILLATOR_SHAPE_SLOPE,
  OSCILLATOR_SHAPE_SQUARE,
  OSCILLATOR_SHAPE_SQUARE_BRIGHT,
  OSCILLATOR_SHAPE_SQUARE_DARK,
  OSCILLATOR_SHAPE_SQUARE_TRIANGLE
};

// At the frequency limit, both pulse width bounds meet at 0.5.
const float kMaxFrequency = 0.25f;
const float kMinFrequency = 0.000001f;

static inline __attribute__((always_inline)) uint32_t Larger(
    uint32_t a, uint32_t b) {
  return a > b ? a : b;
}

class Oscillator {
 public:
  Oscillator() { }
  ~Oscillator() { }

  void Init() {
    phase_ = 0.5f;
    next_sample_ = 0.0f;
    lp_state_ = 1.0f;
    hp_state_ = 0.0f;
    high_ = true;

    frequency_ = 0.001f;
    pw_ = 0.5f;
  }

  // All that a saw or a square with the initial pulse width of 0.5 carries
  // from one block to the next. The other shapes also need the filter states,
  // and a variable width its ramp.
  struct EdgeState {
    float phase;
    float next_sample;
    float frequency;
    bool high;
  };
  EdgeState edge_state() const {
    return { phase_, next_sample_, frequency_, high_ };
  }
  // Call after Init.
  void set_edge_state(const EdgeState& state) {
    phase_ = state.phase;
    next_sample_ = state.next_sample;
    frequency_ = state.frequency;
    high_ = state.high;
  }

  template<OscillatorShape shape>
  void Render(float frequency, float pw, float* out, size_t size) {
    Render<shape, false, false>(frequency, pw, NULL, out, size);
  }
  
  template<OscillatorShape shape>
  void Render(
      float frequency,
      float pw,
      const float* fm,
      float* out,
      size_t size) {
    if (!fm) {
      Render<shape, false, false>(frequency, pw, NULL, out, size);
    } else {
      Render<shape, true, true>(frequency, pw, fm, out, size);
    }
  }

  // Use straight runs between edges while the controls hold. Return 0
  // without writing if the scalar oscillator is needed, 1 on success, or
  // 2 if the slope needs bounded table reads for an edge sample.
  template<bool triangle, int gain, int offset>
  __attribute__((noinline)) int TryShaperHeld(
      float frequency, float pw, float* out, size_t size) {
    static_assert(!triangle || gain == (1 << 28), "triangle in phase units");
    frequency = FiniteClamp(frequency, kMinFrequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    // Below 1, each phase addition can round up by 2^-25. For 264
    // frames that fits the 1e-5 margin in the distance to the next edge.
    // Longer direct calls can cross the edge before the run ends.
    static_assert(kMaxRunSize <= 264, "check phase drift for longer runs");
    if (!size || size > kMaxRunSize ||
        !RampHolds(frequency_, frequency, size) ||
        (!triangle && !RampHolds(pw_, pw, size))) {
      return 0;
    }
    const float f = frequency_;
    const float width = triangle ? 0.5f : pw_;
    const float up = 1.0f / width;
    const float down = 1.0f / (1.0f - width);
    const float per_f = 1.0f / f;
    float phase = phase_;
    float next_sample = next_sample_;
    bool high = high_;
    uint32_t most = 0;
    const auto put = [&](float sample) __attribute__((always_inline)) {
      sample = (2.0f * sample - 1.0f) * gain + offset;
      if (!triangle) most = Larger(most, FloatBits(sample));
      return sample;
    };
    const auto value = [&](float phase) __attribute__((always_inline)) {
      return high ? phase * up : 1.0f - (phase - width) * down;
    };
    do {
      const float steps = FiniteMin(
          ((high ? width : 1.0f) - 0.00001f - phase) * per_f,
          static_cast<float>(static_cast<int32_t>(size)));
      if (steps >= 2.0f && high == (phase < width)) {
        const size_t n = static_cast<size_t>(static_cast<int32_t>(steps));
        // Emit the pending BLEP first. Advance each phase independently
        // in signed power-of-two units so each sum still rounds as before.
        // The last phase supplies the pending sample for the next run.
        *out++ = put(next_sample);
        const float units = triangle ? (high ? 4.0f : -4.0f) * gain : 1.0f;
        const float center = high ? -gain : 3.0f * gain;
        float x = phase * units;
        const float step = f * units;
        Repeat<4>(n - 1, [&]() __attribute__((always_inline)) {
#if defined(__clang__) && __clang_major__ >= 12
#pragma clang fp reassociate(off)
#endif
          x += step;
          if (triangle) {
            // With gain = 2^28, the falling phase is a multiple of
            // 2^-24 in [0.5, 1). Both subtractions before offset are
            // exact. Rising, keep the rounding before adding offset.
            *out++ = (center + x) + offset;
          } else {
            // Double the slope instead of doubling each sample.
            const float twice = high ? x * (up * 2.0f)
                                     : 2.0f - (x - width) * (down * 2.0f);
            *out++ = (twice - 1.0f) * gain + offset;
          }
        });
        phase = RoundedSum(x, step) / units;
        next_sample = value(phase);
        size -= n;
        // Two frames no longer fit before the next edge or reset, so the
        // next one goes straight to the single step.
        if (!size) break;
      }
      --size;
      float this_sample = next_sample;
      next_sample = 0.0f;
      phase += f;
      const float discontinuity = (up + down) * f;
      // Keep stock division at the BLEP edges. A rounded reciprocal
      // suffices only to bound the run above.
      if (high != (phase < width)) {
        const float t = (phase - width) / f;
        this_sample -= stmlib::ThisIntegratedBlepSample(t) * discontinuity;
        next_sample -= stmlib::NextIntegratedBlepSample(t) * discontinuity;
        high = phase < width;
      }
      if (phase >= 1.0f) {
        phase -= 1.0f;
        const float t = phase / f;
        this_sample += stmlib::ThisIntegratedBlepSample(t) * discontinuity;
        next_sample += stmlib::NextIntegratedBlepSample(t) * discontinuity;
        high = true;
      }
      next_sample += value(phase);
      *out++ = put(this_sample);
    } while (size);
    phase_ = phase;
    next_sample_ = next_sample;
    high_ = high;
    return 1 + (most >= FloatBits(256.0f));
  }

  // The waveshaper drives both oscillators with positive frequencies
  // and no external FM. Keep phase and polarity local through the block.
  template<bool triangle>
  PLAITS_COMPACT __attribute__((noinline)) void RenderShaper(
      float frequency, float pw, float* out, size_t size) {
    frequency = FiniteClamp(frequency, kMinFrequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Both shapes can use the same test. The triangle has a fixed width.
    // Stay below the smallest width on a rising slope, or above the
    // largest width and below wrap on a falling slope. Allowing 2^-23 per
    // ramp operation and per phase addition (including width and both
    // increments) costs less than 0.0001 in the accumulated bound.
    if (size == 12) {
      const float max_frequency = FiniteMax(frequency, frequency_);
      const float min_width = triangle ? 0.5f : FiniteMin(pw, pw_);
      const float max_width = triangle ? 0.5f : FiniteMax(pw_, pw);
      if (phase_ + 12.0f * max_frequency + 0.0001f < (high_ ? min_width : 1.0f) &&
          (high_ || phase_ > max_width + 0.0001f)) {
#pragma clang fp reassociate(off)
        float f = frequency_;
        float width = triangle ? 0.5f : pw_;
        const float df = (frequency - f) / 12.0f;
        const float dw = triangle ? 0.0f : (pw - width) / 12.0f;
        float phase = phase_;
        float value = next_sample_;
#pragma clang loop unroll_count(2)
        for (int j = 0; j < 12; ++j) {
          *out++ = 2.0f * value - 1.0f;
          f += df;
          phase += f;
          width += dw;
          value = high_ ? phase * (1.0f / width)
                        : 1.0f - (phase - width) * (1.0f / (1.0f - width));
        }
        phase_ = phase;
        frequency_ = f;
        if (!triangle) pw_ = width;
        next_sample_ = value;
        return;
      }
    }
#endif
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
    float phase = phase_;
    float next_sample = next_sample_;
    bool high = high_;
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;
      const float f = fm.Next();
      const float width = triangle ? 0.5f : pwm.Next();
      phase += f;
      if (__builtin_expect(high == (phase < width) && phase < 1.0f, 1)) {
        const float recip = triangle ? 2.0f :
            1.0f / (high ? width : 1.0f - width);
        next_sample = high ? phase * recip : 1.0f - (phase - width) * recip;
        *out++ = 2.0f * this_sample - 1.0f;
        continue;
      }
      const float up = triangle ? 2.0f : 1.0f / width;
      const float down = triangle ? 2.0f : 1.0f / (1.0f - width);
      if (__builtin_expect(high != (phase < width), 0)) {
        const float t = (phase - width) / f;
        const float discontinuity = (up + down) * f;
        this_sample -= stmlib::ThisIntegratedBlepSample(t) * discontinuity;
        next_sample -= stmlib::NextIntegratedBlepSample(t) * discontinuity;
        high = phase < width;
      }
      if (__builtin_expect(phase >= 1.0f, 0)) {
        phase -= 1.0f;
        const float t = phase / f;
        const float discontinuity = (up + down) * f;
        this_sample += stmlib::ThisIntegratedBlepSample(t) * discontinuity;
        next_sample += stmlib::NextIntegratedBlepSample(t) * discontinuity;
        high = true;
      }
      next_sample += high ? phase * up : 1.0f - (phase - width) * down;
      *out++ = 2.0f * this_sample - 1.0f;
    }
    phase_ = phase;
    next_sample_ = next_sample;
    high_ = high;
  }

  /* Ring-mod hi-hat oscillators keep stable per-block frequencies. This path
   * retains the per-sample frequency trajectory but multiplies BLEP event
   * fractions by a shared block reciprocal instead of dividing per event.
   * Larger control changes use the original path. */
  template<OscillatorShape shape>
  void RenderSteadyReciprocal(float frequency, float pw,
                              float inverse_frequency, float inverse_block_size,
                              float* out, size_t size) {
    if (!size) return;
    CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
    CONSTRAIN(pw, __builtin_fabsf(frequency) * 2.0f,
              1.0f - 2.0f * __builtin_fabsf(frequency))
    const float frequency_error = __builtin_fabsf(frequency_ - frequency);
    if ((shape != OSCILLATOR_SHAPE_SAW &&
         shape != OSCILLATOR_SHAPE_SQUARE) ||
        pw_ != pw || frequency_error > 1.0e-6f * frequency ||
        frequency * static_cast<float>(size) < 1.0f) {
      Render<shape, false, false>(frequency, pw, NULL, out, size);
      return;
    }

    const float frequency_increment =
        (frequency - frequency_) * inverse_block_size;
    float interpolated_frequency = frequency_;
    float next_sample = next_sample_;
    if (shape == OSCILLATOR_SHAPE_SAW) {
      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;
        interpolated_frequency += frequency_increment;
        phase_ += interpolated_frequency;
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
          const float t = phase_ * inverse_frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
        }
        next_sample += phase_;
        *out++ = 2.0f * this_sample - 1.0f;
      }
    } else {
      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;
        interpolated_frequency += frequency_increment;
        phase_ += interpolated_frequency;
        if (high_ ^ (phase_ >= pw)) {
          const float t = (phase_ - pw) * inverse_frequency;
          this_sample += stmlib::ThisBlepSample(t);
          next_sample += stmlib::NextBlepSample(t);
          high_ = phase_ >= pw;
        }
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
          const float t = phase_ * inverse_frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
          high_ = false;
        }
        next_sample += phase_ < pw ? 0.0f : 1.0f;
        this_sample = 2.0f * this_sample - 1.0f;
        *out++ = this_sample;
      }
    }
    next_sample_ = next_sample;
    frequency_ = interpolated_frequency;
    pw_ = pw;
  }

#if FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE || \
    FM1_PLAITS_HIHAT_RINGMOD_STEADY_SAW
  /* True only if fl(v + increment) == v, i.e. a ParameterInterpolator that
   * starts at v > 0 with this increment returns v at every step and writes v
   * back. increment must be the interpolator's own rounded increment toward
   * target: fl((target - v) / n) or fl((target - v) * fl(1 / n)).
   *
   * Division-free sufficient test. Let v lie in [2^e, 2^(e+1)), so its float
   * spacing is u = 2^(e-23). |increment| <= |target - v| / n * (1 + 2^-22)
   * (two roundings). If |target - v| < n * v * 1.4e-8, then, since
   * 1.4e-8 * (1 + 2^-22)^3 < 2^-26 = 1.4901e-8 (the product n * v * 1.4e-8
   * is itself rounded twice), |increment| < v * 2^-26 < 2^(e+1) * 2^-26 =
   * u / 4. Adding less than u / 4 to v rounds back to v in round-to-nearest
   * (the nearest other float is u away above, and at least u / 2 below).
   * Otherwise the sum is formed and compared, kept opaque so the comparison
   * is made on the rounded float, as the interpolator makes it. */
  static inline bool InterpolationIsStationary(
      float v, float target, float n, float increment) {
    if (v == target) return true;
    if (__builtin_fabsf(target - v) < n * v * 1.4e-8f) return true;
    float moved = v + increment;
    __asm__ volatile("" : "+r"(moved));
    return moved == v;
  }
#endif

#if FM1_PLAITS_HIHAT_RINGMOD_STEADY_SAW
  // The ring-modulator saws start at pw = 0.5 and never change it.
  // Even a clipped frequency is <= 0.25, so the width clamp leaves that
  // value intact. Their ramp and phase can run locally for every block.
  // Other callers and the host counters keep the stationary shortcut.
  template<bool ring_saw = false>
  __attribute__((always_inline)) bool TrySteadySaw(
      float frequency, float pw, float inverse_frequency,
      float inverse_block_size, bool reciprocal_entry,
      float* out, size_t size) {
    if (!size) return ring_saw;
    CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
    const float n = static_cast<float>(size);
    const float v = frequency_;
    if (!ring_saw) {
      CONSTRAIN(pw, __builtin_fabsf(frequency) * 2.0f,
                1.0f - 2.0f * __builtin_fabsf(frequency))
      if (pw_ != pw || !(v > 0.0f)) return false;
    }
    // Mirror of RenderSteadyReciprocal's own fallback test.
    const bool reciprocal = reciprocal_entry &&
        !(__builtin_fabsf(v - frequency) > 1.0e-6f * frequency ||
          frequency * n < 1.0f);
    const float increment = reciprocal
        ? (frequency - v) * inverse_block_size
        : (frequency - v) / n;
    if (!ring_saw && !InterpolationIsStationary(v, frequency, n, increment)) {
      return false;
    }

    float phase = phase_;
    float next_sample = next_sample_;
    if (reciprocal) {
      float f = v;
      while (size--) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
        if (ring_saw) f += increment;
        float this_sample = next_sample;
        next_sample = 0.0f;
        phase += f;
        if (__builtin_expect(phase >= 1.0f, 0)) {
          phase -= 1.0f;
          const float t = phase * inverse_frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
        }
        next_sample += phase;
        *out++ = 2.0f * this_sample - 1.0f;
      }
      frequency_ = f;
    } else {
      float f = v;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(12)
#endif
      while (size--) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
        f += increment;
#endif
        float this_sample = next_sample;
        next_sample = 0.0f;
        phase += f;
        if (__builtin_expect(phase >= 1.0f, 0)) {
          phase -= 1.0f;
          float t = phase / f;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
        }
        next_sample += phase;
        *out++ = 2.0f * this_sample - 1.0f;
      }
      frequency_ = f;
    }
    phase_ = phase;
    next_sample_ = next_sample;
    return true;
  }
#endif

#if FM1_PLAITS_HIHAT_RINGMOD_PHASE_CLOSED_FORM
  /* Exact closed form for n sequential float additions p <- fl(p + v) that
   * stay inside one binade. Returns true with *phase = the value those n
   * additions produce, and that value below limit; returns false (caller
   * falls back to the additions themselves) whenever the closed form does
   * not apply or the result would not be below limit.
   *
   * Let B = 2^e be the largest power of two <= p0, u = B * 2^-23 the float
   * spacing in [B, 2B), and suppose 0 < v < B. Every float in [B, 2B) is a
   * multiple of u. Write v = m * u + r with m an integer and |r| <= u / 2.
   * If |r| < u / 2 and p_k, p_k + m * u both lie in [B, 2B), the exact sum
   * p_k + v is within u / 2 of the float p_k + m * u, strictly, so
   * round-to-nearest gives fl(p_k + v) = p_k + m * u: each addition adds
   * exactly w = m * u, and p_n = p0 + n * w, an integer multiple of u, as
   * long as p_n < 2B (the sums increase, so that covers every step).
   *
   * Float evaluation, each step exact:
   *   w = fl(B + v) - B. B + v lies in [B, 2B), so fl rounds v to a
   *       multiple of u, and the subtraction of B is exact (Sterbenz).
   *   A tie (|r| = u / 2, where the rounding direction of a real step
   *       depends on the parity of p_k) shows as |w - v| = u / 2 exactly
   *       (w - v is a multiple of ulp(v) below 2^24 ulp(v): representable);
   *       ties are refused.
   *   n * w: if the true product is below B it is an integer below 2^23
   *       times u, representable, so fl is exact; if not, fl(n * w) >= B
   *       and the final test fails. p0 + n * w: a multiple of u; below 2B
   *       it is representable, so fl is exact; otherwise fl >= 2B and the
   *       final test fails.
   * The two intermediates are kept opaque so a reassociating compiler
   * cannot cancel (B + v) - B. */
  static inline bool AccumulateInBinade(
      float* phase, float v, float n, float limit) {
    const float p0 = *phase;
    uint32_t bits;
    __builtin_memcpy(&bits, &p0, sizeof(bits));
    bits &= 0x7f800000u;
    float base;
    __builtin_memcpy(&base, &bits, sizeof(base));
    // Normal, positive binade with room for u / 2, and 0 < v < B.
    if (!(base >= 1.0e-30f) || !(p0 >= base) || !(v > 0.0f) || !(v < base)) {
      return false;
    }
    float sum = base + v;
    __asm__ volatile("" : "+r"(sum));
    float w = sum - base;
    __asm__ volatile("" : "+r"(w));
    const float half_spacing = base * 5.9604644775390625e-08f;  // B * 2^-24
    if (__builtin_fabsf(w - v) == half_spacing) return false;
    const float top = base + base;
    const float end = p0 + n * w;
    if (!(end < top) || !(end < limit)) return false;
    *phase = end;
    return true;
  }
#endif

#if FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE
  // Ring-modulator squares start high at phase 0.5 and use a fixed
  // width of 0.5. Positive increments of at most 0.25 cannot cross
  // both edges in one step. Keep the next BLEP sample across blocks.
  __attribute__((noinline)) void ApplyRingSquare(
      float frequency, float* saw, size_t size) {
    if (!size) return;
    CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
    float f = frequency_;
    const float step = (frequency - f) / static_cast<float>(size);
    float phase = phase_;
    float next = next_sample_;
    bool high = high_;
    while (size--) {
      float sample = next;
      f += step;
      phase += f;
      // Both edge tests are false in the lower half of the cycle.
      if (phase < 0.5f) {
        next = high ? 1.0f : 0.0f;
      } else if (__builtin_expect(phase >= 1.0f, 0)) {
        phase -= 1.0f;
        const float t = phase / f;
        sample -= stmlib::ThisBlepSample(t);
        next = -stmlib::NextBlepSample(t);
        high = false;
      } else if (!high) {
        const float t = (phase - 0.5f) / f;
        sample += stmlib::ThisBlepSample(t);
        next = 1.0f + stmlib::NextBlepSample(t);
        high = true;
      } else {
        next = 1.0f;
      }
      *saw++ *= 2.0f * sample - 1.0f;
    }
    phase_ = phase;
    frequency_ = f;
    next_sample_ = next;
    high_ = high;
  }

  /* Exact shortcut for a SQUARE render whose output is one constant level.
   *
   * Render<OSCILLATOR_SHAPE_SQUARE>(frequency, pw, out, size) computes, per
   * sample, v += dv; pw' += dpw; phase += v; then a BLEP correction if the
   * phase crossed pw' or 1, and out = 2 * this_sample - 1. If
   *   (a) pw_ == pw            (so dpw = +0 and pw' stays pw),
   *   (b) v stays positive throughout the ramp,
   *   (c) high_ == (phase_ >= pw) and next_sample_ == (high_ ? 1 : 0)
   *       (no BLEP residue is pending), and
   *   (d) the final phase is below the next crossing (pw when low, 1 when high),
   * then phase increases monotonically without a crossing and the output
   * remains +1 or -1. On R3 the ring modulator steps frequency and phase
   * in render order, rounding each addition. Other targets require stationary
   * frequency. Commit both values only after the crossing check succeeds.
   * frequency * size < 1 is required so that both
   * entry points used by the ring-mod hi-hat (Render and
   * RenderSteadyReciprocal) would have run the plain Render loop mirrored
   * here. */
  template<bool ring_square = false>
  __attribute__((always_inline)) bool TryConstantSquare(
      float frequency, float pw, size_t size, float* level) {
    if (!size) return false;
    CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
    const float n = static_cast<float>(size);
    const float v = frequency_;
    const bool high = high_;
    float phase = phase_;
    // The ring squares maintain these invariants from Init. Other
    // users may switch waveform or pulse width between calls.
    if (!ring_square) {
      CONSTRAIN(pw, __builtin_fabsf(frequency) * 2.0f,
                1.0f - 2.0f * __builtin_fabsf(frequency))
      if (pw_ != pw || !(frequency * n < 1.0f) ||
          !(v > 0.0f) || high != (phase >= pw)) return false;
    }
    const float dv = (frequency - v) / n;
    if (next_sample_ != (high ? 1.0f : 0.0f)) return false;
    const float limit = high ? 1.0f : pw;
    float f = v;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(12)
    for (size_t i = 0; i < size; ++i) {
#pragma clang fp reassociate(off)
      f += dv;
      phase += f;
    }
    if (!(f > 0.0f)) return false;
#else
    {
      if (!InterpolationIsStationary(v, frequency, n, dv)) return false;
#if FM1_PLAITS_HIHAT_RINGMOD_PHASE_CLOSED_FORM
      if (!AccumulateInBinade(&phase, v, n, limit))
#endif
      {
        phase = phase_;
        for (size_t i = 0; i < size; ++i) {
          phase += v;
          __asm__ volatile("" : "+r"(phase));
        }
      }
    }
#endif
    if (!(phase < limit)) return false;
    frequency_ = f;
    phase_ = phase;
    *level = high ? 1.0f : -1.0f;
    return true;
  }
#endif

  template<OscillatorShape shape, bool has_external_fm, bool through_zero_fm>
  void Render(
      float frequency,
      float pw,
      const float* external_fm,
      float* out,
      size_t size) {
    
    if (!has_external_fm) {
      if (!through_zero_fm) {
        CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
      } else {
        CONSTRAIN(frequency, -kMaxFrequency, kMaxFrequency);
      }
      CONSTRAIN(pw, __builtin_fabsf(frequency) * 2.0f, 1.0f - 2.0f * __builtin_fabsf(frequency))
    }
    
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
  
    float next_sample = next_sample_;
  
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;

      float frequency = fm.Next();
      if (has_external_fm) {
        frequency *= (1.0f + *external_fm++);
        if (!through_zero_fm) {
          CONSTRAIN(frequency, kMinFrequency, kMaxFrequency);
        } else {
          CONSTRAIN(frequency, -kMaxFrequency, kMaxFrequency);
        }
      }
      float pw = (shape == OSCILLATOR_SHAPE_SQUARE_TRIANGLE ||
                  shape == OSCILLATOR_SHAPE_TRIANGLE) ? 0.5f : pwm.Next();
      if (has_external_fm) {
        CONSTRAIN(pw, __builtin_fabsf(frequency) * 2.0f, 1.0f - 2.0f * __builtin_fabsf(frequency))
      }
      phase_ += frequency;
      
      if (shape <= OSCILLATOR_SHAPE_SAW) {
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
          float t = phase_ / frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
        } else if (through_zero_fm && phase_ < 0.0f) {
          float t = phase_ / frequency;
          phase_ += 1.0f;
          this_sample += stmlib::ThisBlepSample(t);
          next_sample += stmlib::NextBlepSample(t);
        }
        next_sample += phase_;

        if (shape == OSCILLATOR_SHAPE_SAW) {
          *out++ = 2.0f * this_sample - 1.0f;
        } else {
          lp_state_ += 0.25f * ((hp_state_ - this_sample) - lp_state_);
          *out++ = 4.0f * lp_state_;
          hp_state_ = this_sample;
        }
      } else if (shape <= OSCILLATOR_SHAPE_SLOPE) {
        float slope_up = 2.0f;
        float slope_down = 2.0f;
        if (shape == OSCILLATOR_SHAPE_SLOPE) {
          slope_up = 1.0f / (pw);
          slope_down = 1.0f / (1.0f - pw);
        }
        if (high_ ^ (phase_ < pw)) {
          float t = (phase_ - pw) / frequency;
          float discontinuity = (slope_up + slope_down) * frequency;
          if (through_zero_fm && frequency < 0.0f) {
            discontinuity = -discontinuity;
          }
          this_sample -= stmlib::ThisIntegratedBlepSample(t) * discontinuity;
          next_sample -= stmlib::NextIntegratedBlepSample(t) * discontinuity;
          high_ = phase_ < pw;
        }
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
          float t = phase_ / frequency;
          float discontinuity = (slope_up + slope_down) * frequency;
          this_sample += stmlib::ThisIntegratedBlepSample(t) * discontinuity;
          next_sample += stmlib::NextIntegratedBlepSample(t) * discontinuity;
          high_ = true;
        } else if (through_zero_fm && phase_ < 0.0f) {
          float t = phase_ / frequency;
          phase_ += 1.0f;
          float discontinuity = (slope_up + slope_down) * frequency;
          this_sample -= stmlib::ThisIntegratedBlepSample(t) * discontinuity;
          next_sample -= stmlib::NextIntegratedBlepSample(t) * discontinuity;
          high_ = false;
        }
        next_sample += high_
          ? phase_ * slope_up
          : 1.0f - (phase_ - pw) * slope_down;
        *out++ = 2.0f * this_sample - 1.0f;
      } else {
        if (high_ ^ (phase_ >= pw)) {
          float t = (phase_ - pw) / frequency;
          float discontinuity = 1.0f;
          if (through_zero_fm && frequency < 0.0f) {
            discontinuity = -discontinuity;
          }
          this_sample += stmlib::ThisBlepSample(t) * discontinuity;
          next_sample += stmlib::NextBlepSample(t) * discontinuity;
          high_ = phase_ >= pw;
        }
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
          float t = phase_ / frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
          high_ = false;
        } else if (through_zero_fm && phase_ < 0.0f) {
          float t = phase_ / frequency;
          phase_ += 1.0f;
          this_sample += stmlib::ThisBlepSample(t);
          next_sample += stmlib::NextBlepSample(t);
          high_ = true;
        }
        next_sample += phase_ < pw ? 0.0f : 1.0f;
        
        if (shape == OSCILLATOR_SHAPE_SQUARE_TRIANGLE) {
          const float integrator_coefficient = frequency * 0.0625f;
          this_sample = 128.0f * (this_sample - 0.5f);
          lp_state_ += integrator_coefficient * (this_sample - lp_state_);
          *out++ = lp_state_;
        } else if (shape == OSCILLATOR_SHAPE_SQUARE_DARK) {
          const float integrator_coefficient = frequency * 2.0f;
          this_sample = 4.0f * (this_sample - 0.5f);
          lp_state_ += integrator_coefficient * (this_sample - lp_state_);
          *out++ = lp_state_;
        } else if (shape == OSCILLATOR_SHAPE_SQUARE_BRIGHT) {
          const float integrator_coefficient = frequency * 2.0f;
          this_sample = 2.0f * this_sample - 1.0f;
          lp_state_ += integrator_coefficient * (this_sample - lp_state_);
          *out++ = (this_sample - lp_state_) * 0.5f;
        } else {
          this_sample = 2.0f * this_sample - 1.0f;
          *out++ = this_sample;
        }
      }
    }
    next_sample_ = next_sample;
  }
  
 private:
  // Oscillator state.
  float phase_;
  float next_sample_;
  float lp_state_;
  float hp_state_;
  bool high_;

  // For interpolation of parameters.
  float frequency_;
  float pw_;
  
  DISALLOW_COPY_AND_ASSIGN(Oscillator);
};

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_OSCILLATOR_H_
