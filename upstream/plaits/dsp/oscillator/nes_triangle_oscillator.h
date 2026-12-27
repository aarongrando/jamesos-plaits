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
// Triangle waveform approximated by 16 discrete steps.

#ifndef PLAITS_DSP_OSCILLATOR_NES_TRIANGLE_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_NES_TRIANGLE_OSCILLATOR_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "plaits/dsp/oscillator/wavetable_oscillator.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/resources.h"

namespace plaits {

template<int num_bits=5>
class NESTriangleOscillator {
 public:
  NESTriangleOscillator() { }
  ~NESTriangleOscillator() { }
  
  inline void Init() {
    phase_ = 0.0f;
    step_ = 0;
    ascending_ = true;
    next_sample_ = 0.0f;
    frequency_ = 0.001f;
  }
  
  inline void Render(float frequency, float* out, size_t size,
                     bool in_blocks = false) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    frequency = FiniteMin(frequency, 0.25f);
    if (in_blocks && size > kBlockSize) {
      float next = frequency_ + (frequency - frequency_) / float(kBlockSize);
#if defined(__clang__)
      __asm__("" : "+r"(next));
#endif
      if (size % kBlockSize == 0 && next == frequency_) {
        Process(frequency_, out, size);
      } else {
        for (size_t i = 0; i < size; i += kBlockSize) {
          Process(frequency, out + i, std::min(kBlockSize, size - i));
        }
      }
    } else {
      Process(frequency, out, size);
    }
  }

 private:
  void Process(float frequency, float* out, size_t size) {
    float phase = phase_;
    float next_sample = next_sample_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // A positive ramp below half a step per sample stays entirely in
    // the stepped waveform. Over 24 additions the rounding error of a
    // 32-step ramp is below 1e-6. Leave a margin at both limits.
    if (__builtin_expect(kNumSteps == 32 &&
        (size <= kMaxBlockSize || frequency_ == frequency) &&
        frequency_ > 1.0e-6f && frequency > 1.0e-6f &&
        FiniteMax(frequency_, frequency) < 0.5f / kNumStepsF - 5.0e-6f, 1)) {
      int step = step_;
      float boundary = (step + 1) * (1.0f / kNumStepsF);
      float level = static_cast<float>(step < kHalf ? step : kTop - step);
      const float target = frequency_;
      float f = target;
      const float df = (frequency - target) / static_cast<float>(size);
      const float* end = out + size;
      while (out != end) {
        // Stop on exactly the same step as the scalar oscillator. Until
        // then the stored sample has one of the 16 plateau levels.
        if (end - out >= 4) {
          const float level_out = level * kScale - 1.0f;
          float pending = next_sample * kScale - 1.0f;
          float* first = out;
#define PLAITS_CHIP_PAIR(sample) \
          "r4 = %[f] + %[df] (f)\n" \
          "r5 = %[phase] + r4 (f)\n" \
          "iff (r5 >= %[boundary]) goto .LnesExit%=\n" \
          "%[f] = r4 + %[df] (f) #\n" \
          "[%[out]++=4] = " sample "\n" \
          "%[phase] = r5 + %[f] (f)\n" \
          "iff (%[phase] >= %[boundary]) goto .LnesOdd%=\n" \
          "[%[out]++=4] = %[value]\n"
          __asm__ volatile(
              ".LnesNext%=:\n"
              PLAITS_CHIP_PAIR("%[pending]")
              PLAITS_CHIP_PAIR("%[value]")
              "%[pending] = %[value]\n"
              "if (%[out] < %[limit]) goto .LnesNext%=\n"
              "goto .LnesExit%=\n"
              ".LnesOdd%=:\n"
              "%[f] = r4\n"
              "%[phase] = r5\n"
              ".LnesExit%=:\n"
              : [phase] "+&r"(phase), [f] "+&r"(f), [out] "+&w"(out),
                [pending] "+&w"(pending)
              : [value] "w"(level_out), [limit] "r"(end - 3),
                [boundary] "r"(boundary), [df] "r"(df)
              : "r4", "r5", "memory", "cc");
#undef PLAITS_CHIP_PAIR
          if (out != first) next_sample = level;
          if (out == end) break;
        }
        float sample = next_sample;
        f += df;
        phase += f;
        next_sample = level;
        if (__builtin_expect(phase >= boundary, 0)) {
          ++step;
          if (step == kNumSteps) {
            step = 0;
            phase -= 1.0f;
          }
          // The two turning points repeat the same level. Elsewhere
          // the edge is one unit high, with a signed BLEP on each side.
          if (step & (kHalf - 1)) {
            const float t = (phase - boundary) / f;
            const float sign = step < kHalf ? 1.0f : -1.0f;
            level += sign;
            next_sample = level;
            sample += stmlib::ThisBlepSample(t) * sign;
            next_sample += stmlib::NextBlepSample(t) * sign;
          }
          boundary = (step + 1) * (1.0f / kNumStepsF);
        }
        *out++ = sample * kScale - 1.0f;
      }
      frequency_ = f;
      step_ = step;
      ascending_ = step < kHalf;
      phase_ = phase;
      next_sample_ = next_sample;
      return;
    }
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    // A ramp can start in the stepped region and cross into the
    // smooth triangle within one block. Share the step correction
    // through the fade. Above it, the step gain is exactly zero.
    while (size--) {
      const float f = fm.Next();
      phase += f;
      phase_ = phase;
      float this_sample = next_sample;
      if (__builtin_expect(f >= 1.0f / kNumStepsF, 0)) {
        next_sample = NextSample<true>(f, 0.0f, 2.0f / kScale, this_sample);
      } else {
        const float fade = FiniteMax(
            (f - 0.5f / kNumStepsF) * (2.0f * kNumStepsF), 0.0f);
        next_sample = NextSample<true>(
            f, 1.0f - fade, fade * 2.0f / kScale, this_sample);
      }
      phase = phase_;
      *out++ = this_sample * kScale - 1.0f;
    }
#else
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    while (size--) {
      const float f = fm.Next();
      phase += f;
      // In the stepped region, a sample that stays in the current cell
      // only consumes any correction left over from the preceding edge.
      if (__builtin_expect(f <= 0.5f / kNumStepsF &&
          static_cast<int>(phase * kNumStepsF) == step_, 1)) {
        *out++ = next_sample * kScale - 1.0f;
        next_sample = static_cast<float>(step_ < kHalf ? step_ : kTop - step_);
        continue;
      }

      phase_ = phase;
      // Outside the crossfade, one waveform has exactly zero gain.
      float this_sample = next_sample;
      if (f <= 0.5f / kNumStepsF) {
        next_sample = NextSample<false>(f, 1.0f, 0.0f, this_sample);
      } else if (f >= 1.0f / kNumStepsF) {
        next_sample = NextSample<true>(f, 0.0f, 2.0f / kScale, this_sample);
      } else {
        const float fade = (f - 0.5f / kNumStepsF) * 2.0f * kNumStepsF;
        next_sample = NextSample<true>(f, 1.0f - fade, fade * 2.0f / kScale, this_sample);
      }
      phase = phase_;
      *out++ = this_sample * kScale - 1.0f;
    }
#endif
    phase_ = phase;
    next_sample_ = next_sample;
  }
  static constexpr int kNumSteps = 1 << num_bits;
  static constexpr int kHalf = kNumSteps / 2;
  static constexpr int kTop = kNumSteps != 2 ? kNumSteps - 1 : 2;
  static constexpr float kNumStepsF = static_cast<float>(kNumSteps);
  static constexpr float kScale = kNumSteps != 2
      ? 4.0f / static_cast<float>(kTop - 1)
      : 2.0f;

  template<bool smooth_component>
  __attribute__((always_inline)) inline float NextSample(
      float frequency, float nes_gain, float tri_gain, float& this_sample) {
    float next_sample = 0.0f;
    // Handle the discontinuity at the top of the naive triangle.
    if (__builtin_expect(ascending_ && phase_ >= 0.5f, 0)) {
      float discontinuity = 4.0f * frequency * tri_gain;
      if (discontinuity) {
        float t = (phase_ - 0.5f) / frequency;
        this_sample -= stmlib::ThisIntegratedBlepSample(t) * discontinuity;
        next_sample -= stmlib::NextIntegratedBlepSample(t) * discontinuity;
      }
      ascending_ = false;
    }

    int next_step = static_cast<int>(phase_ * kNumStepsF);
    if (next_step != step_) {
      bool wrap = false;
      if (next_step >= kNumSteps) {
        phase_ -= 1.0f;
        next_step -= kNumSteps;
        wrap = true;
      }

      float discontinuity = next_step < kHalf ? 1.0f : -1.0f;
      if (kNumSteps == 2) {
        discontinuity = -discontinuity;
      } else {
        if (next_step == 0 || next_step == kHalf) {
          discontinuity = 0.0f;
        }
      }

      // Handle the discontinuity at each step of the NES triangle.
      discontinuity *= nes_gain;
      if (discontinuity) {
        float frac = (phase_ * kNumStepsF - static_cast<float>(next_step));
        float t = frac / (frequency * kNumStepsF);
        this_sample += stmlib::ThisBlepSample(t) * discontinuity;
        next_sample += stmlib::NextBlepSample(t) * discontinuity;
      }

      // Handle the discontinuity at the bottom of the naive triangle.
      if (__builtin_expect(wrap, 0)) {
        float discontinuity = 4.0f * frequency * tri_gain;
        if (discontinuity) {
          float t = phase_ / frequency;
          this_sample += stmlib::ThisIntegratedBlepSample(t) * discontinuity;
          next_sample += stmlib::NextIntegratedBlepSample(t) * discontinuity;
        }
        ascending_ = true;
      }
    }
    step_ = next_step;

    // Contribution from NES triangle.
    next_sample += nes_gain * \
        static_cast<float>(step_ < kHalf ? step_ : kTop - step_);

    // The omitted product is positive zero throughout the normalized phase.
    if (smooth_component) {
      next_sample += tri_gain *
          (phase_ < 0.5f ? 2.0f * phase_ : 2.0f - 2.0f * phase_);
    } else {
      next_sample += 0.0f;
    }
    return next_sample;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;
  int step_;
  bool ascending_;

  // For interpolation of parameters.
  float frequency_;

  DISALLOW_COPY_AND_ASSIGN(NESTriangleOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_NES_TRIANGLE_OSCILLATOR_H_
