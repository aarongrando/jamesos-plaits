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
// Two hard-sync'ed square waves with a meta-parameter, also faking PWM.
// Based on VariableShapeOscillator, with hard-coded pulse width (0.5),
// waveshape (only square), and sync enabled by default.

#ifndef PLAITS_DSP_OSCILLATOR_SUPERSQUARE_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_SUPERSQUARE_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include <algorithm>

namespace plaits {

class SuperSquareOscillator {
 public:
  SuperSquareOscillator() { }
  ~SuperSquareOscillator() { }

  void Init() {
    master_phase_ = 0.0f;
    slave_phase_ = 0.0f;
    next_sample_ = 0.0f;
    high_ = false;
  
    master_frequency_ = 0.0f;
    slave_frequency_ = 0.01f;
  }
  
  void Render(
      float frequency,
      float shape,
      float* out,
      size_t size) {
    float master_frequency = frequency;
    frequency *= shape < 0.5f
        ? (0.51f + 0.98f * shape)
        : 1.0f + 16.0f * (shape - 0.5f) * (shape - 0.5f);

    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    frequency = FiniteMin(frequency, kMaxFrequency);

    stmlib::ParameterInterpolator master_fm(
        &master_frequency_, master_frequency, size);
    stmlib::ParameterInterpolator fm(&slave_frequency_, frequency, size);

    float next_sample = next_sample_;
    
    float master_phase = master_phase_;
    float slave_phase = slave_phase_;
    bool high = high_;
    // Until the next half-cycle edge or master reset, emit the pending
    // sample and queue the constant level (2 * boundary - 1, zero or one).
    float boundary = high ? 1.0f : 0.5f;
    float plateau = high ? 1.0f : 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Both ramps are bounded by their endpoints, up to rounding.
    // With each frequency capped at 0.25, 0.0001 covers the error
    // in twelve frequency and phase additions. If neither oscillator
    // reaches an edge, keep the exact additions and fill the plateau.
    if (__builtin_expect(
            size == 12 &&
            master_phase + 12.0f * FiniteMax(master_frequency_, master_frequency)
                < 0.9999f &&
            slave_phase + 12.0f * FiniteMax(slave_frequency_, frequency)
                < boundary - 0.0001f, 0)) {
#pragma clang fp reassociate(off)
#pragma clang loop unroll(full)
      for (int i = 0; i < 12; ++i) {
        master_phase += master_fm.Next();
        slave_phase += fm.Next();
        *out++ = 2.0f * next_sample - 1.0f;
        next_sample = plateau;
      }
    } else
#endif
    while (size--) {
      bool reset = false;
      bool transition_during_reset = false;
      float reset_time = 0.0f;

      float this_sample = next_sample;
      next_sample = 0.0f;
    
      const float master_frequency = master_fm.Next();
      const float slave_frequency = fm.Next();

      master_phase += master_frequency;
      const float advanced = slave_phase + slave_frequency;
      if (__builtin_expect(advanced < boundary &&
                           master_phase < 1.0f, 1)) {
        slave_phase = advanced;
        next_sample = plateau;
        *out++ = 2.0f * this_sample - 1.0f;
        continue;
      }
      if (master_phase >= 1.0f) {
        master_phase -= 1.0f;
        reset_time = master_phase / master_frequency;
      
        float slave_phaseat_reset = slave_phase + \
            (1.0f - reset_time) * slave_frequency;
        reset = true;
        if (slave_phaseat_reset >= 1.0f) {
          slave_phaseat_reset -= 1.0f;
          transition_during_reset = true;
        }
        if (!high && slave_phaseat_reset >= 0.5f) {
          transition_during_reset = true;
        }
        float value = slave_phaseat_reset < 0.5f ? 0.0f : 1.0f;
        this_sample -= value * stmlib::ThisBlepSample(reset_time);
        next_sample -= value * stmlib::NextBlepSample(reset_time);
      }
      
      slave_phase = advanced;
      // With increments capped at a quarter cycle the advanced phase
      // stays below 1.5. A wrap therefore leaves it below the rising
      // edge, so neither edge needs to be visited twice.
      if (transition_during_reset || !reset) {
        if (!high && slave_phase >= 0.5f) {
          float t = (slave_phase - 0.5f) / slave_frequency;
          this_sample += stmlib::ThisBlepSample(t);
          next_sample += stmlib::NextBlepSample(t);
          high = true;
        }
      
        if (high && slave_phase >= 1.0f) {
          slave_phase -= 1.0f;
          float t = slave_phase / slave_frequency;
          this_sample -= stmlib::ThisBlepSample(t);
          next_sample -= stmlib::NextBlepSample(t);
          high = false;
        }
      }
    
      if (reset) {
        slave_phase = reset_time * slave_frequency;
        high = false;
      }
    
      plateau = high ? 1.0f : 0.0f;
      boundary = high ? 1.0f : 0.5f;
      next_sample += slave_phase < 0.5f ? 0.0f : 1.0f;
      *out++ = 2.0f * this_sample - 1.0f;
    }
    
    master_phase_ = master_phase;
    slave_phase_ = slave_phase;
    high_ = high;
    next_sample_ = next_sample;
  }

 private:
  // Oscillator state.
  float master_phase_;
  float slave_phase_;
  float next_sample_;
  bool high_;

  // For interpolation of parameters.
  float master_frequency_;
  float slave_frequency_;

  DISALLOW_COPY_AND_ASSIGN(SuperSquareOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_SUPERSQUARE_OSCILLATOR_H_
