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
// Sinewave multiplied by and sync'ed to a carrier.

#ifndef PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class ZOscillator {
 public:
  ZOscillator() { }
  ~ZOscillator() { }

  // HoldPhase / ReleasePhase bracket blocks in which this oscillator is not
  // rendered while another oscillator at the same frequency keeps running.
  // HoldPhase replaces the phase by its offset to the running oscillator;
  // ReleasePhase turns the offset back into a phase, so the two oscillators
  // come back with the phase relation they had.
  // The discontinuity phase runs at twice the carrier; the formant is synced
  // to it and is corrected by its next reset.
  float carrier_phase() const { return carrier_phase_; }
  void HoldPhase(float running_phase) {
    carrier_phase_ = WrapPhase(carrier_phase_ - running_phase);
  }
  void ReleasePhase(float running_phase) {
    carrier_phase_ = WrapPhase(carrier_phase_ + running_phase);
    discontinuity_phase_ = WrapPhase(2.0f * carrier_phase_);
  }
  static inline float WrapPhase(float x) {
    x -= static_cast<float>(static_cast<int32_t>(x));
    return x < 0.0f ? x + 1.0f : x;
  }

  void Init() {
    carrier_phase_ = 0.0f;
    discontinuity_phase_ = 0.0f;
    formant_phase_ = 0.0f;
    next_sample_ = 0.0f;
  
    carrier_frequency_ = 0.0f;
    formant_frequency_ = 0.0f;
    carrier_shape_ = 0.0f;
    mode_ = 0.0f;
  }
  
  void Render(
      float carrier_frequency,
      float formant_frequency,
      float carrier_shape,
      float mode,
      float* out,
      size_t size) {
    if (carrier_frequency >= kMaxFrequency * 0.5f) {
      carrier_frequency = kMaxFrequency * 0.5f;
    }
    if (formant_frequency >= kMaxFrequency) {
      formant_frequency = kMaxFrequency;
    }
    
    // Phases and the pending sample live in locals for the whole block.
    float carrier_phase = carrier_phase_;
    float discontinuity_phase = discontinuity_phase_;
    float formant_phase = formant_phase_;
    float next_sample = next_sample_;

    // A ramp that ends one rounding step short of its target leaves the state
    // a few ulp away from it; treat that as steady (relative 3e-7).
    const bool held = Near(carrier_frequency, carrier_frequency_) &&
        Near(formant_frequency, formant_frequency_) &&
        Near(carrier_shape, carrier_shape_) &&
        Near(mode, mode_);

    if (held) {
      // Controls are steady: no ramps, and everything that depends only on
      // mode and shape is computed once per block (from the current state).
      const float f0 = carrier_frequency_;
      const float f1 = formant_frequency_;
      const float mode = mode_;
      const float carrier_shape = carrier_shape_;
      const float two_f0 = 2.0f * f0;
      float offset;
      float phase_shift;
      if (mode < 0.333f) {
        offset = 1.0f;
        phase_shift = 0.25f + mode * 1.50f;
      } else if (mode < 0.666f) {
        phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
        offset = -SamplePhase<false>(phase_shift);
      } else {
        phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
        offset = 0.001f;
      }
      const bool shape_low = carrier_shape < 0.5f;
      const float shape_2 = carrier_shape * 2.0f;
      const float shape_half = carrier_shape * 0.5f;

      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;

        discontinuity_phase += two_f0;
        carrier_phase += f0;

        if (__builtin_expect(discontinuity_phase >= 1.0f, 0)) {
          discontinuity_phase -= 1.0f;
          const float reset_time = discontinuity_phase / two_f0;

          float carrier_phase_before = carrier_phase >= 1.0f ? 1.0f : 0.5f;
          float carrier_phase_after = carrier_phase >= 1.0f ? 0.0f : 0.5f;
          float before = BeforeReset(carrier_phase_before, carrier_shape, offset);
          float after = Z(
              carrier_phase_after, 0.0f, 0.0f, carrier_shape, mode);
          float discontinuity = after - before;
          this_sample += discontinuity * stmlib::ThisBlepSample(reset_time);
          next_sample += discontinuity * stmlib::NextBlepSample(reset_time);
          formant_phase = reset_time * f1;

          if (carrier_phase > 1.0f) {
            carrier_phase = discontinuity_phase * 0.5f;
          }
        } else {
          formant_phase += f1;
          if (formant_phase >= 1.0f) {
            formant_phase -= 1.0f;
          }
        }

        *out++ = this_sample;
        if (carrier_phase >= 1.0f) {
          carrier_phase -= 1.0f;
        }

        float ramp_down = 0.5f *
            (1.0f + SamplePhase<false>(0.5f * discontinuity_phase + 0.25f));
        const float discontinuity = SamplePhase<true>(formant_phase + phase_shift);
        float contour;
        if (shape_low) {
          if (carrier_phase >= 0.5f) {
            ramp_down *= shape_2;
          }
          contour = 1.0f + (SamplePhase<true>(carrier_phase + 0.25f) - 1.0f) * shape_2;
        } else {
          contour = SamplePhase<true>(carrier_phase + shape_half);
        }
        next_sample += (ramp_down * (offset + discontinuity) - offset) * contour;
      }
    } else {
      stmlib::ParameterInterpolator carrier_frequency_modulation(
          &carrier_frequency_, carrier_frequency, size);
      stmlib::ParameterInterpolator formant_frequency_modulation(
          &formant_frequency_, formant_frequency, size);
      stmlib::ParameterInterpolator carrier_shape_modulation(
          &carrier_shape_, carrier_shape, size);
      stmlib::ParameterInterpolator mode_modulation(
          &mode_, mode, size);

      auto render = [&](bool may_reset) __attribute__((always_inline)) {
        while (size--) {
          float this_sample = next_sample;
          next_sample = 0.0f;

          const float f0 = carrier_frequency_modulation.Next();
          const float f1 = formant_frequency_modulation.Next();

          discontinuity_phase += 2.0f * f0;
          carrier_phase += f0;
          const bool reset = may_reset && discontinuity_phase >= 1.0f;

          if (__builtin_expect(reset, 0)) {
            discontinuity_phase -= 1.0f;
            const float reset_time = discontinuity_phase / (2.0f * f0);

            float carrier_phase_before = carrier_phase >= 1.0f ? 1.0f : 0.5f;
            float carrier_phase_after = carrier_phase >= 1.0f ? 0.0f : 0.5f;
            float before = BeforeReset(
                carrier_phase_before,
                carrier_shape_modulation.subsample(1.0f - reset_time),
                Offset(mode_modulation.subsample(1.0f - reset_time)));
            float after = Z(
                carrier_phase_after,
                0.0f,
                0.0f,
                carrier_shape_modulation.subsample(1.0f),
                mode_modulation.subsample(1.0f));
            float discontinuity = after - before;
            this_sample += discontinuity * stmlib::ThisBlepSample(reset_time);
            next_sample += discontinuity * stmlib::NextBlepSample(reset_time);
            formant_phase = reset_time * f1;

            if (carrier_phase > 1.0f) {
              carrier_phase = discontinuity_phase * 0.5f;
            }
          } else {
            formant_phase += f1;
            if (formant_phase >= 1.0f) {
              formant_phase -= 1.0f;
            }
          }

          *out++ = this_sample;
          if (carrier_phase >= 1.0f) {
            carrier_phase -= 1.0f;
          }

          next_sample += Z(
              carrier_phase,
              discontinuity_phase,
              formant_phase,
              carrier_shape_modulation.Next(),
              mode_modulation.Next());
        }
      };
      // The reset phase advances at twice the carrier frequency. Leave a
      // 0.0001 cycle margin for the rounded pitch ramp and phase additions.
      const float max_f0 = std::max(carrier_frequency_, carrier_frequency);
      if (size <= kMaxBlockSize &&
          discontinuity_phase + 2.0f * size * max_f0 < 0.9999f) {
        render(false);
      } else {
        render(true);
      }
    }

    carrier_phase_ = carrier_phase;
    discontinuity_phase_ = discontinuity_phase;
    formant_phase_ = formant_phase;
    next_sample_ = next_sample;
  }

  static inline bool Near(float target, float state) {
    float d = target - state;
    if (d < 0.0f) d = -d;
    float a = target < 0.0f ? -target : target;
    return d <= 3.0e-7f * a + 1.0e-10f;
  }

 private:
  // Keep two table bases for R3 scaled loads of adjacent samples.
  // This avoids rebuilding the address of the second tap per lookup.
  template<bool wrap>
  __attribute__((always_inline)) static inline float SamplePhase(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    const float cell = phase * kSineLUTSize;
    MAKE_INTEGRAL_FRACTIONAL(cell);
    const int index = wrap
        ? cell_integral & ((1 << kSineLUTBits) - 1)
        : cell_integral;
    const float a = lut_sine[index];
    const float* second = lut_sine + 1;
    __asm__("" : "+r"(second));
    return a + (second[index] - a) * cell_fractional;
#else
    return wrap ? SineWrappedCell(phase) : SineNoWrap(phase);
#endif
  }

  __attribute__((noinline)) static float Z(
      float c, float d, float f, float shape, float mode) {
    float ramp_down = 0.5f * (1.0f + SamplePhase<false>(0.5f * d + 0.25f));
    
    float offset;
    float phase_shift;
    if (__builtin_expect(mode < 0.333f, 0)) {
      offset = 1.0f;
      phase_shift = 0.25f + mode * 1.50f;
    } else if (__builtin_expect(mode < 0.666f, 1)) {
      phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
      offset = -SamplePhase<false>(phase_shift);
    } else {
      phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
      offset = 0.001f;
    }
    
    float discontinuity = SamplePhase<true>(f + phase_shift);
    float contour;
    if (shape < 0.5f) {
      shape *= 2.0f;
      if (c >= 0.5f) {
        ramp_down *= shape;
      }
      contour = 1.0f + (SamplePhase<true>(c + 0.25f) - 1.0f) * shape;
    } else {
      contour = SamplePhase<true>(c + shape * 0.5f);
    }
    return (ramp_down * (offset + discontinuity) - offset) * contour;
  }

  static inline float Offset(float mode) {
    if (mode < 0.333f) return 1.0f;
    if (mode >= 0.666f) return 0.001f;
    return -SamplePhase<false>(0.7495f - (mode - 0.33f) * 0.75f);
  }

  static inline float BeforeReset(float c, float shape, float offset) {
    // The ramp has reached zero at phase 1, so the formant drops out.
    // The carrier is at 0.5 or 1.0. Below half shape the contour sine
    // is therefore exactly -1 or +1, respectively.
    const float contour = shape < 0.5f
        ? (c < 1.0f ? 1.0f - 4.0f * shape : 1.0f)
        : SamplePhase<true>(c + shape * 0.5f);
    return -offset * contour;
  }

  // Oscillator state.
  float carrier_phase_;
  float discontinuity_phase_;
  float formant_phase_;
  float next_sample_;

  // For interpolation of parameters.
  float carrier_frequency_;
  float formant_frequency_;
  float carrier_shape_;
  float mode_;
  
  DISALLOW_COPY_AND_ASSIGN(ZOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_
