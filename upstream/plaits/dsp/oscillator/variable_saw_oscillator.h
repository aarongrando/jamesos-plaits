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
// Saw with variable slope or notch

#ifndef PLAITS_DSP_OSCILLATOR_VARIABLE_SAW_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_VARIABLE_SAW_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include <algorithm>

#include "plaits/dsp/oscillator/oscillator.h"

#include "plaits/dsp/oscillator/linear_run.h"
#include "plaits/dsp/oscillator/phase_run.h"

namespace plaits {

const float kVariableSawNotchDepth = 0.2f;

class VariableSawOscillator {
 public:
  VariableSawOscillator() { }
  ~VariableSawOscillator() { }

  void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    previous_pw_ = 0.5f;
    high_ = false;
  
    frequency_ = 0.01f;
    pw_ = 0.5f;
    waveshape_ = 0.0f;
  }
  
  // Add a scaled block whose controls all hold their stored values.
  // Returns false, with nothing rendered, if one of them moves.
  __attribute__((noinline)) bool TryHeld(
      float frequency, float pw, float waveshape, float gain,
      float* out, size_t size) {
    frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    if (!size || !Holds(frequency_, frequency, size) ||
        !Holds(pw_, pw, size) || !Holds(waveshape_, waveshape, size)) {
      return false;
    }
    RenderHeld(gain, out, size);
    return true;
  }

  // For moving controls.
  void Render(
      float frequency,
      float pw,
      float waveshape,
      float* out,
      size_t size) {
    frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // If twelve times the target already spans a cycle, the conservative
    // phase bound below cannot accept either segment.
    if (size == 12 && frequency < 1.0f / 12.0f) {
#pragma clang fp reassociate(off)
      const float max_f = FiniteMax(frequency, frequency_);
      const float min_pw = FiniteMin(pw, pw_);
      // On the rising segment the notch is the phase and only the
      // positive triangle slope contributes. Stay below the minimum width
      // by a margin for rounding all twelve ramp and phase additions.
      if (phase_ + 12.0f * max_f + 0.0001f < min_pw) {
        float phase = phase_, f = frequency_, width = pw_;
        float shape = waveshape_, next = next_sample_;
        const float df = (frequency - f) / 12.0f;
        const float dw = (pw - width) / 12.0f;
        const float ds = (waveshape - shape) / 12.0f;
#pragma clang loop unroll_count(3)
        for (int i = 0; i < 12; ++i) {
          *out++ = (2.0f * next - 1.0f) / (1.0f + kVariableSawNotchDepth);
          f += df;
          width += dw;
          shape += ds;
          phase += f;
          const float triangle = phase * (1.0f / width);
          const float notch = phase;
          next = notch * (1.0f - shape) + triangle * shape;
        }
        previous_pw_ = pw_ = width;
        phase_ = phase;
        frequency_ = f;
        waveshape_ = shape;
        next_sample_ = next;
        return;
      }
      // On the falling segment the notch is constant. A moving width
      // cannot reach this phase and the phase cannot reach wrap.
      if (high_ && phase_ > FiniteMax(pw_, pw) + 0.0001f &&
          phase_ + 12.0f * max_f < 0.9999f) {
        float phase = phase_, f = frequency_, width = pw_;
        float shape = waveshape_, next = next_sample_;
        const float df = (frequency - f) / 12.0f;
        const float dw = (pw - width) / 12.0f;
        const float ds = (waveshape - shape) / 12.0f;
#pragma clang loop unroll_count(3)
        for (int i = 0; i < 12; ++i) {
          *out++ = (2.0f * next - 1.0f) / (1.0f + kVariableSawNotchDepth);
          f += df;
          width += dw;
          shape += ds;
          phase += f;
          const float triangle = 1.0f - (phase - width) * (1.0f / (1.0f - width));
          const float notch = 1.0f + kVariableSawNotchDepth;
          next = notch * (1.0f - shape) + triangle * shape;
        }
        previous_pw_ = pw_ = width;
        phase_ = phase;
        frequency_ = f;
        waveshape_ = shape;
        next_sample_ = next;
        return;
      }
    }
#endif

    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
    stmlib::ParameterInterpolator waveshape_modulation(
        &waveshape_, waveshape, size);

    float next_sample = next_sample_;
    
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;
    
      const float frequency = fm.Next();
      const float pw = pwm.Next();
      const float waveshape = waveshape_modulation.Next();
      const float triangle_amount = waveshape;
      const float notch_amount = 1.0f - waveshape;
      const float slope_up = 1.0f / (pw);
      const float slope_down = 1.0f / (1.0f - pw);

      phase_ += frequency;
      
      if (!high_ && phase_ >= pw) {
        const float triangle_step = (slope_up + slope_down) * frequency * triangle_amount;
        const float notch = (kVariableSawNotchDepth + 1.0f - pw) * notch_amount;
        const float t = (phase_ - pw) / (previous_pw_ - pw + frequency);
        this_sample += notch * stmlib::ThisBlepSample(t);
        next_sample += notch * stmlib::NextBlepSample(t);
        this_sample -= triangle_step * stmlib::ThisIntegratedBlepSample(t);
        next_sample -= triangle_step * stmlib::NextIntegratedBlepSample(t);
        high_ = true;
      } else if (phase_ >= 1.0f) {
        phase_ -= 1.0f;
        const float triangle_step = (slope_up + slope_down) * frequency * triangle_amount;
        const float notch = (kVariableSawNotchDepth + 1.0f) * notch_amount;
        const float t = phase_ / frequency;
        this_sample -= notch * stmlib::ThisBlepSample(t);
        next_sample -= notch * stmlib::NextBlepSample(t);
        this_sample += triangle_step * stmlib::ThisIntegratedBlepSample(t);
        next_sample += triangle_step * stmlib::NextIntegratedBlepSample(t);
        high_ = false;
      }
    
      next_sample += ComputeNaiveSample(
          phase_,
          pw,
          slope_up,
          slope_down,
          triangle_amount,
          notch_amount);
      previous_pw_ = pw;

      *out++ = (2.0f * this_sample - 1.0f) / (1.0f + kVariableSawNotchDepth);
    }
    
    next_sample_ = next_sample;
  }


  // True when the first interpolated step rounds back to `current`: the
  // ramp then holds its stored bits for the whole call.
  static inline bool Holds(float current, float target, size_t size) {
    const float first = current + (target - current) / static_cast<float>(size);
    uint32_t a, b;
    __builtin_memcpy(&a, &current, sizeof(a));
    __builtin_memcpy(&b, &first, sizeof(b));
    return a == b;
  }

  // Straight runs up to the next edge, then single frames across it.
  inline void RenderHeld(float gain, float* out, size_t size) {
    const float frequency = frequency_;
    const float pw = pw_;
    const float triangle_amount = waveshape_;
    const float notch_amount = 1.0f - waveshape_;
    const float slope_up = 1.0f / (pw);
    const float slope_down = 1.0f / (1.0f - pw);
    const float per_frequency = 1.0f / frequency;
    const auto scale = [&](float sample) __attribute__((always_inline)) {
      // (2 * sample - 1) / (1 + depth) with both terms halved exactly.
      return (sample - 0.5f) / ((1.0f + kVariableSawNotchDepth) * 0.5f) * gain;
    };
    float phase = phase_;
    float next_sample = next_sample_;
    float previous_pw = previous_pw_;
    bool high = high_;

    const auto blend = [&](float phase) __attribute__((always_inline)) {
      return ComputeNaiveSample(
          phase, pw, slope_up, slope_down, triangle_amount, notch_amount);
    };

    do {
      const float limit = (high || pw >= 1.0f) ? 1.0f : pw;
      const float steps = FiniteMin(
          (limit - 0.00001f - phase) * per_frequency,
          static_cast<float>(static_cast<int32_t>(size)));
      if (steps >= 2.0f && high == (phase >= pw)) {
        const size_t n = static_cast<size_t>(static_cast<int32_t>(steps));
        const float notch = (1.0f + kVariableSawNotchDepth) * notch_amount;
        auto step = [&](bool falling) __attribute__((always_inline)) {
          *out++ += scale(next_sample);
          phase += frequency;
          const float tri =
              falling ? 1.0f - (phase - pw) * slope_down : phase * slope_up;
          next_sample = (falling ? notch : phase * notch_amount) +
              tri * triangle_amount;
        };
        if (triangle_amount < 1e-30f) {
          // The notch alone. A ramp to shape 0 can stall just above it,
          // too low to change the sum: no phase here is below one step.
          *out++ += scale(next_sample);
          phase = RoundedSum(phase, frequency);
          if (high) {
            const float value = scale(1.0f + kVariableSawNotchDepth);
#pragma clang loop unroll_count(8)
            for (size_t i = 1; i < n; ++i) *out++ += value;
            phase = AdvanceRun(phase, frequency, per_frequency, n - 1);
          } else {
#pragma clang loop unroll_count(8)
            for (size_t i = 1; i < n; ++i) {
#pragma clang fp reassociate(off)
              *out++ += scale(phase);
              phase += frequency;
            }
          }
          next_sample = high ? 1.0f + kVariableSawNotchDepth : phase;
        } else if (high) {
#pragma clang loop unroll_count(2)
          for (size_t i = 0; i < n; ++i) step(true);
        } else {
#pragma clang loop unroll_count(4)
          for (size_t i = 0; i < n; ++i) step(false);
        }
        previous_pw = pw;
        size -= n;
        // Two frames no longer fit before the next edge or reset, so the
        // next one goes straight to the single step.
        if (!size) break;
      }
      --size;

      float this_sample = next_sample;
      next_sample = 0.0f;
      phase += frequency;

      const bool rising = !high && phase >= pw;
      if (rising || phase >= 1.0f) {
        float t;
        float notch;
        float triangle_step =
            (slope_up + slope_down) * frequency * triangle_amount;
        if (rising) {
          t = (phase - pw) / (previous_pw - pw + frequency);
          notch = (kVariableSawNotchDepth + 1.0f - pw) * notch_amount;
        } else {
          phase -= 1.0f;
          t = phase / frequency;
          notch = (kVariableSawNotchDepth + 1.0f) * -notch_amount;
          triangle_step = -triangle_step;
        }
        this_sample += notch * stmlib::ThisBlepSample(t);
        next_sample += notch * stmlib::NextBlepSample(t);
        this_sample -= triangle_step * stmlib::ThisIntegratedBlepSample(t);
        next_sample -= triangle_step * stmlib::NextIntegratedBlepSample(t);
        high = rising;
      }

      next_sample += blend(phase);
      previous_pw = pw;
      *out++ += scale(this_sample);
    } while (size);

    phase_ = phase;
    next_sample_ = next_sample;
    previous_pw_ = previous_pw;
    high_ = high;
  }

 private:
  inline float ComputeNaiveSample(
      float phase,
      float pw,
      float slope_up,
      float slope_down,
      float triangle_amount,
      float notch_amount) const {
    float notch_saw = phase < pw ? phase : 1.0f + kVariableSawNotchDepth;
    float triangle = phase < pw
        ? phase * slope_up
        : 1.0f - (phase - pw) * slope_down;
    return notch_saw * notch_amount + triangle * triangle_amount;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;
  float previous_pw_;
  bool high_;

  // For interpolation of parameters.
  float frequency_;
  float pw_;
  float waveshape_;

  DISALLOW_COPY_AND_ASSIGN(VariableSawOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_VARIABLE_SAW_OSCILLATOR_H_
