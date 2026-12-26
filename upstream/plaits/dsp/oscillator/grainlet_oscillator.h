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
// A phase-distortd single cycle sine * another continuously running sine,
// the whole thing synced to a main oscillator.

#ifndef PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class GrainletOscillator {
 public:
  GrainletOscillator() { }
  ~GrainletOscillator() { }

  // HoldPhase / ReleasePhase bracket blocks in which this oscillator is not
  // rendered while another oscillator at the same frequency keeps running.
  // HoldPhase replaces the phase by its offset to the running oscillator;
  // ReleasePhase turns the offset back into a phase, so the two oscillators
  // come back with the phase relation they had.
  // The formant is synced to the carrier and is corrected by its next reset.
  float carrier_phase() const { return carrier_phase_; }
  void HoldPhase(float running_phase) {
    carrier_phase_ = WrapPhase(carrier_phase_ - running_phase);
  }
  void ReleasePhase(float running_phase) {
    carrier_phase_ = WrapPhase(carrier_phase_ + running_phase);
  }
  static inline float WrapPhase(float x) {
    x -= static_cast<float>(static_cast<int32_t>(x));
    return x < 0.0f ? x + 1.0f : x;
  }

  void Init() {
    carrier_phase_ = 0.0f;
    formant_phase_ = 0.0f;
    next_sample_ = 0.0f;
  
    carrier_frequency_ = 0.0f;
    formant_frequency_ = 0.0f;
    carrier_shape_ = 0.0f;
    carrier_bleed_ = 0.0f;
  }
  
  // Both synchronized formants use the same carrier and modulation ramps.
  // The engine consumes the sum. Other callers may still request
  // separate formants in the two output buffers.
  template<bool sum = false>
  void RenderPair(
      GrainletOscillator& other,
      float carrier_frequency,
      float formant_frequency,
      float other_formant_frequency,
      float carrier_shape,
      float carrier_bleed,
      float* out,
      float* aux,
      size_t size) {
    {
      const float max_carrier_frequency = kMaxFrequency * 0.5f;
      const float carrier_target =
          FiniteMin(carrier_frequency, max_carrier_frequency);
      const float formant_target = FiniteMin(formant_frequency, kMaxFrequency);
      const float other_target =
          FiniteMin(other_formant_frequency, kMaxFrequency);
      // A ramp that ends a few ulp short of its target counts as steady.
      if (Near(carrier_target, carrier_frequency_) &&
          Near(formant_target, formant_frequency_) &&
          Near(other_target, other.formant_frequency_) &&
          Near(carrier_shape, carrier_shape_) &&
          Near(carrier_bleed, carrier_bleed_)) {
        RenderPairSteady<sum>(other, out, aux, size);
        other.carrier_phase_ = carrier_phase_;
        other.carrier_frequency_ = carrier_frequency_;
        other.carrier_shape_ = carrier_shape_;
        other.carrier_bleed_ = carrier_bleed_;
        return;
      }
      stmlib::ParameterInterpolator carrier_frequency_modulation(
          &carrier_frequency_, carrier_target, size);
      stmlib::ParameterInterpolator formant_frequency_modulation(
          &formant_frequency_, formant_target, size);
      stmlib::ParameterInterpolator other_frequency_modulation(
          &other.formant_frequency_, other_target, size);
      stmlib::ParameterInterpolator shape_modulation(&carrier_shape_, carrier_shape, size);
      stmlib::ParameterInterpolator bleed_modulation(&carrier_bleed_, carrier_bleed, size);

      float phase = carrier_phase_;
      float formant = formant_phase_;
      float other_formant = other.formant_phase_;
      float next = next_sample_;
      float other_next = other.next_sample_;
      auto render = [&](bool may_reset) __attribute__((always_inline)) {
        while (size--) {
          float sample = next;
          float other_sample = other_next;
          next = 0.0f;
          other_next = 0.0f;
          const float f0 = carrier_frequency_modulation.Next();
          const float f1 = formant_frequency_modulation.Next();
          const float f2 = other_frequency_modulation.Next();
          const float shape = shape_modulation.Next();
          phase += f0;
          if (__builtin_expect(may_reset && phase >= 1.0f, 0)) {
            phase -= 1.0f;
            const float t = phase / f0;
            // Sample before advancing the bleed ramp. The target rounds
            // the reset denominator separately from the next grainlet.
            const float bleed = bleed_modulation.subsample(1.0f);
            const float step = ResetStep(shape, bleed);
            const float front = step * stmlib::ThisBlepSample(t);
            const float tail = step * stmlib::NextBlepSample(t);
            sample += front;
            other_sample += front;
            next += tail;
            other_next += tail;
            formant = t * f1;
            other_formant = t * f2;
          } else {
            formant += f1;
            if (__builtin_expect(formant >= 1.0f, 0)) formant -= 1.0f;
            other_formant += f2;
            if (__builtin_expect(other_formant >= 1.0f, 0)) other_formant -= 1.0f;
          }
          if (sum) {
            *out++ = sample + other_sample;
          } else {
            *out++ = sample;
            *aux++ = other_sample;
          }
          const float carrier = Carrier(phase, shape);
          const float bleed = bleed_modulation.Next();
          // Both formants are back in [0, 1). Keep the BLEP tails and
          // advance every ramp even when the carrier is silent.
          // With zero bleed, the denominator is exactly one.
          if (__builtin_expect(carrier != 0.0f, 1)) {
            next += carrier * (ReadFormant(formant) + bleed) / (1.0f + bleed);
            other_next += carrier * (ReadFormant(other_formant) + bleed) / (1.0f + bleed);
          }
        }
      };
      // Bound the monotone pitch ramp by its larger endpoint. The 0.0001
      // cycle margin covers rounding of the ramp and phase over 24 samples.
      const float max_f0 = FiniteMax(carrier_frequency_, carrier_target);
      if (size <= kMaxBlockSize && phase + size * max_f0 < 0.9999f) {
        render(false);
      } else {
        render(true);
      }
      carrier_phase_ = phase;
      formant_phase_ = formant;
      other.formant_phase_ = other_formant;
      next_sample_ = next;
      other.next_sample_ = other_next;
    }
    // Keep both oscillators' state consistent through block boundaries.
    other.carrier_phase_ = carrier_phase_;
    other.carrier_frequency_ = carrier_frequency_;
    other.carrier_shape_ = carrier_shape_;
    other.carrier_bleed_ = carrier_bleed_;
  }

 private:
  static inline float ReadFormant(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep two table bases for R3 scaled-index loads. Both formants
    // already wrap their phases before entering this interpolation.
    const float cell = phase * kSineLUTSize;
    MAKE_INTEGRAL_FRACTIONAL(cell);
    const float a = lut_sine[cell_integral];
    const float* second = lut_sine + 1;
    __asm__("" : "+r"(second));
    return a + (second[cell_integral] - a) * cell_fractional;
#else
    return SineNoWrap(phase);
#endif
  }

  static inline bool Near(float target, float state) {
    float d = target - state;
    if (d < 0.0f) d = -d;
    float a = target < 0.0f ? -target : target;
    return d <= 3.0e-7f * a + 1.0e-10f;
  }

  // Block with steady controls: no ramps; the carrier shape curve and the
  // grainlet normalisation are set up once per block from the current state.
  template<bool sum>
  void RenderPairSteady(
      GrainletOscillator& other, float* out, float* aux, size_t size) {
    const float f0 = carrier_frequency_;
    const float f1 = formant_frequency_;
    const float f2 = other.formant_frequency_;
    const float shape = carrier_shape_;
    const float bleed = carrier_bleed_;

    float shape_scaled = shape * 3.0f;
    MAKE_INTEGRAL_FRACTIONAL(shape_scaled);
    const float t = 1.0f - shape_scaled_fractional;
    const int mode = shape_scaled_integral == 0 ? 0
        : (shape_scaled_integral == 1 ? 1 : 2);
    float k0 = 0.0f, bp = 0.0f, k1a = 0.0f, k1b = 0.0f, k2 = 0.0f;
    if (mode == 0) {
      k0 = 1.0f + t * t * t * 15.0f;
    } else if (mode == 1) {
      bp = 0.001f + 0.499f * t * t * t;
      k1a = 0.5f / bp;
      k1b = 0.5f / (1.0f - bp);
    } else {
      const float t2 = 1.0f - t;
      k2 = 0.5f + t2 * t2 * t2 * 14.5f;
    }
#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
    const float inv_norm = 1.0f / (1.0f + bleed);
#endif

    float phase = carrier_phase_;
    float formant = formant_phase_;
    float other_formant = other.formant_phase_;
    float next = next_sample_;
    float other_next = other.next_sample_;
    const auto render = [&](bool quiet_unison) __attribute__((always_inline)) {
      while (size--) {
        float sample = next;
        float other_sample = other_next;
        next = 0.0f;
        other_next = 0.0f;
        phase += f0;
        if (!quiet_unison && __builtin_expect(phase >= 1.0f, 0)) {
          phase -= 1.0f;
          const float tt = phase / f0;
          const float step = ResetStep(shape, bleed);
          const float front = step * stmlib::ThisBlepSample(tt);
          const float tail = step * stmlib::NextBlepSample(tt);
          sample += front;
          other_sample += front;
          next += tail;
          other_next += tail;
          formant = tt * f1;
          if (!quiet_unison) other_formant = tt * f2;
        } else {
          formant += f1;
          if (__builtin_expect(formant >= 1.0f, 0)) formant -= 1.0f;
          if (!quiet_unison) {
            other_formant += f2;
            if (__builtin_expect(other_formant >= 1.0f, 0)) other_formant -= 1.0f;
          }
        }
        float p;
        if (!quiet_unison && mode == 0) {
          p = FiniteMin(phase * k0, 1.0f);
          p += 0.75f;
        } else if (quiet_unison || mode == 1) {
          if (phase < bp) {
            p = phase * k1a;
          } else {
            p = 0.5f + (phase - bp) * k1b;
          }
          p += 0.75f;
        } else {
          p = 0.25f + phase * k2;
          p = FiniteMin(p, 0.75f);
        }
        const float carrier = (ReadWrappedSine<true>(p) + 1.0f) * 0.25f;
        // At unison both formants often visit the very same table position.
        // Keep their BLEP tails separate even when this sample is shared.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // R3 rounds the normalized carrier once for both formants.
        // At zero bleed the divisor is exactly one.
        float gain = quiet_unison ? carrier : carrier / (1.0f + bleed);
        __asm__("" : "+r"(gain));
        const float value = gain *
            (ReadFormant(formant) + (quiet_unison ? 0.0f : bleed));
        next += value;
        other_next += (quiet_unison || formant == other_formant)
            ? value : gain * (ReadFormant(other_formant) + bleed);
#else
        const float value = carrier * (ReadFormant(formant) + bleed) * inv_norm;
        next += value;
        other_next += (quiet_unison || formant == other_formant)
            ? value : carrier * (ReadFormant(other_formant) + bleed) * inv_norm;
#endif
        if (sum) {
          *out++ = sample + other_sample;
        } else {
          *out++ = sample;
          *aux++ = other_sample;
        }
      }
    };
    // With equal phases and frequencies the two formants stay in unison.
    // Specialize the two-slope carrier with no bleed and no phase reset.
    // The margin covers rounding of up to kMaxRunSize phase additions.
    // Pending samples can differ at entry, so still add them independently.
    if (sum && formant == other_formant && f1 == f2 && mode == 1 &&
        bleed == 0.0f && size <= kMaxRunSize && phase + float(size) * f0 < 0.9999f) {
      render(true);
      other_formant = formant;
    } else {
      render(false);
    }
    carrier_phase_ = phase;
    formant_phase_ = formant;
    other.formant_phase_ = other_formant;
    next_sample_ = next;
    other.next_sample_ = other_next;
  }

  // The two clipped phases, 1.75 and 0.75, both land exactly on
  // lut_sine[384] = -1. Their shifted and scaled carrier is zero.
  inline float Carrier(float phase, float shape) {
    shape *= 3.0f;
    // The first two shape ranges use 1 minus the fractional part.
    // Only the third needs the integer part, including the 3.0 endpoint.
    if (__builtin_expect(shape < 1.0f, 1)) {
      const float t = 1.0f - shape;
      phase = phase * (1.0f + t * t * t * 15.0f);
      if (__builtin_expect(phase >= 1.0f, 0)) {
        return 0.0f;
      }
      phase += 0.75f;
    } else if (shape < 2.0f) {
      const float t = 2.0f - shape;
      float breakpoint = 0.001f + 0.499f * t * t * t;
      if (phase < breakpoint) {
        phase *= (0.5f / breakpoint);
      } else {
        phase = 0.5f + (phase - breakpoint) * 0.5f / (1.0f - breakpoint);
      }
      phase += 0.75f;
    } else {
      const float t = shape - static_cast<int32_t>(shape);
      phase = 0.25f + phase * (0.5f + t * t * t * 14.5f);
      if (phase >= 0.75f) return 0.0f;
    }
    return (ReadOffsetSine<false>(phase) + 1.0f) * 0.25f;
  }

  // At the carrier wrap the grainlet ends at zero in all three modes.
  // The first two also restart at zero. The third starts at the positive
  // sine peak, while both formants restart at sin(0).
  static inline float ResetStep(float shape, float bleed) {
    return shape * 3.0f >= 2.0f ? 0.5f * bleed / (1.0f + bleed) : 0.0f;
  }

  // Oscillator state.
  float carrier_phase_;
  float formant_phase_;
  float next_sample_;

  // For interpolation of parameters.
  float carrier_frequency_;
  float formant_frequency_;
  float carrier_shape_;
  float carrier_bleed_;
  
  DISALLOW_COPY_AND_ASSIGN(GrainletOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_
