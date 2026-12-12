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

namespace plaits {

const float kVariableSawNotchDepth = 0.2f;

class VariableSawOscillator {
 public:
  VariableSawOscillator() { }
  ~VariableSawOscillator() { }

  // HoldPhase / ReleasePhase bracket blocks in which this oscillator is not
  // rendered while another oscillator at the same frequency keeps running.
  // HoldPhase replaces the phase by its offset to the running oscillator;
  // ReleasePhase turns the offset back into a phase, so the two oscillators
  // come back with the phase relation they had.
  float phase() const { return phase_; }
  void HoldPhase(float running_phase) {
    phase_ = WrapPhase(phase_ - running_phase);
  }
  void ReleasePhase(float running_phase) {
    phase_ = WrapPhase(phase_ + running_phase);
    high_ = phase_ >= pw_;
  }
  static inline float WrapPhase(float x) {
    x -= static_cast<float>(static_cast<int32_t>(x));
    return x < 0.0f ? x + 1.0f : x;
  }

  void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    previous_pw_ = 0.5f;
    high_ = false;
  
    frequency_ = 0.01f;
    pw_ = 0.5f;
    waveshape_ = 0.0f;
  }
  
  void Render(
      float frequency,
      float pw,
      float waveshape,
      float* out,
      size_t size) {
    frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);

    if (size && Holds(frequency_, frequency, size) && Holds(pw_, pw, size) &&
        Holds(waveshape_, waveshape, size)) {
      RenderHeld(out, size);
      return;
    }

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

  // Render() for a block whose controls all hold their stored values: state in
  // locals, slopes once, a short path for samples without an edge. Same
  // operations as the general loop, except the constant output scaling is
  // a multiply by the reciprocal (rounding level).
  inline void RenderHeld(float* out, size_t size) {
    const float frequency = frequency_;
    const float pw = pw_;
    const float triangle_amount = waveshape_;
    const float notch_amount = 1.0f - waveshape_;
    const float slope_up = 1.0f / (pw);
    const float slope_down = 1.0f / (1.0f - pw);
    const float scale = 1.0f / (1.0f + kVariableSawNotchDepth);
    float phase = phase_;
    float next_sample = next_sample_;
    float previous_pw = previous_pw_;
    bool high = high_;

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // With no triangle, every sample before the notch is just the phase.
    if (size == 12 && triangle_amount == 0.0f &&
        phase + frequency * 12.0f + 0.0001f < FiniteMin(pw, 1.0f)) {
#pragma clang loop unroll_count(3)
      for (int i = 0; i < 12; ++i) {
#pragma clang fp reassociate(off)
        // Preserve the R3 held loop's multiply-then-subtract rounding.
        *out++ = next_sample * (2.0f * scale) - scale;
        phase += frequency;
        next_sample = phase;
      }
      previous_pw_ = pw;
      phase_ = phase;
      next_sample_ = next_sample;
      return;
    }
#endif
    while (size) {
      const size_t run_start = size;
      const float threshold = (high || pw >= 1.0f) ? 1.0f : pw;
      while (size) {
        const float next_phase = phase + frequency;
        if (next_phase >= threshold) {
          break;
        }
        phase = next_phase;
        const float quiet_this_sample = next_sample;
        // Select the segment once for both the notch and the triangle.
        if (phase < pw) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          // Keep the rounding of the rising triangle. Factoring phase
          // out of the two terms would change the mix.
#pragma clang fp reassociate(off)
#endif
          if (triangle_amount == 0.0f) {
            next_sample = phase;
          } else {
            const float triangle = phase * slope_up;
            next_sample = phase * notch_amount + triangle * triangle_amount;
          }
        } else {
          const float triangle = 1.0f - (phase - pw) * slope_down;
          const float notch = 1.0f + kVariableSawNotchDepth;
          next_sample = notch * notch_amount + triangle * triangle_amount;
        }
        *out++ = (2.0f * quiet_this_sample - 1.0f) * scale;
        --size;
      }
      if (size != run_start) {
        previous_pw = pw;
      }
      if (!size) {
        break;
      }
      --size;

      float this_sample = next_sample;
      next_sample = 0.0f;
      phase += frequency;

      if (!high && phase >= pw) {
        const float notch = (kVariableSawNotchDepth + 1.0f - pw) * notch_amount;
        const float t = (phase - pw) / (previous_pw - pw + frequency);
        this_sample += notch * stmlib::ThisBlepSample(t);
        next_sample += notch * stmlib::NextBlepSample(t);
        if (triangle_amount != 0.0f) {
          const float triangle_step =
              (slope_up + slope_down) * frequency * triangle_amount;
          this_sample -= triangle_step * stmlib::ThisIntegratedBlepSample(t);
          next_sample -= triangle_step * stmlib::NextIntegratedBlepSample(t);
        }
        high = true;
      } else if (phase >= 1.0f) {
        phase -= 1.0f;
        const float notch = (kVariableSawNotchDepth + 1.0f) * notch_amount;
        const float t = phase / frequency;
        this_sample -= notch * stmlib::ThisBlepSample(t);
        next_sample -= notch * stmlib::NextBlepSample(t);
        if (triangle_amount != 0.0f) {
          const float triangle_step =
              (slope_up + slope_down) * frequency * triangle_amount;
          this_sample += triangle_step * stmlib::ThisIntegratedBlepSample(t);
          next_sample += triangle_step * stmlib::NextIntegratedBlepSample(t);
        }
        high = false;
      }

      next_sample += ComputeNaiveSample(
          phase, pw, slope_up, slope_down, triangle_amount, notch_amount);
      previous_pw = pw;
      *out++ = (2.0f * this_sample - 1.0f) * scale;
    }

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
