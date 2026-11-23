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
    segment_ = 0.0f;
    
    frequency_ = 0.001f;
    saw_8_gain_ = 0.0f;
    saw_4_gain_ = 0.0f;
    saw_2_gain_ = 0.0f;
    saw_1_gain_ = 0.0f;
  }
  
  inline void Render(
      float frequency,
      const float* unshifted_registration,
      float gain,
      float* out,
      size_t size) {
    frequency *= 8.0f;
    
    // Deal with very high frequencies by shifting everything 1 or 2 octave
    // down: Instead of playing the 1st harmonic of a 8kHz wave, we play the
    // second harmonic of a 4kHz wave.
    size_t shift = 0;
    while (frequency > 0.5f) {
      shift += 2;
      frequency *= 0.5f;
    }
    // Frequency is just too high.
    if (shift >= 8) {
      return;
    }
    
    float registration[7];
    std::fill(&registration[0], &registration[shift], 0.0f);
    std::copy(
        &unshifted_registration[0],
        &unshifted_registration[7 - shift],
        &registration[shift]);
    
    // The gain state is kept pre-scaled by powers of two (saw_8 * 0.25,
    // saw_4 * 0.5, saw_2 * 1, saw_1 * 2) so that the per-sample multiplications
    // by 0.125, 0.25, 0.5 and the final 2.0 vanish. Scaling by a power of two
    // commutes exactly with every rounded operation below (no change in output
    // bits), including the interpolation increments.
    const float saw_8_target =
        (registration[0] + 2.0f * registration[1]) * gain * 0.25f;
    const float saw_4_target =
        (registration[2] - registration[1] + 2.0f * registration[3]) * gain
            * 0.5f;
    const float saw_2_target =
        (registration[4] - registration[3] + 2.0f * registration[5]) * gain;
    const float saw_1_target = (registration[6] - registration[5]) * gain * 2.0f;

    // Steady controls: every ramp state within a few ulp of its target. The
    // block then runs with constants (no ramp adds, no increments to keep live,
    // no divides); the output changes by rounding noise only.
    if (Near(frequency, frequency_) && Near(saw_8_target, saw_8_gain_) &&
        Near(saw_4_target, saw_4_gain_) && Near(saw_2_target, saw_2_gain_) &&
        Near(saw_1_target, saw_1_gain_)) {
      RenderSteady(out, size);
      return;
    }

    RenderRamped(frequency, saw_8_target, saw_4_target, saw_2_target,
                 saw_1_target, out, size);
  }
 
 private:
  __attribute__((noinline)) void RenderRamped(
      float frequency, float saw_8_target, float saw_4_target,
      float saw_2_target, float saw_1_target, float* out, size_t size) {
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator saw_8_gain_modulation(
        &saw_8_gain_, saw_8_target, size);
    stmlib::ParameterInterpolator saw_4_gain_modulation(
        &saw_4_gain_, saw_4_target, size);
    stmlib::ParameterInterpolator saw_2_gain_modulation(
        &saw_2_gain_, saw_2_target, size);
    stmlib::ParameterInterpolator saw_1_gain_modulation(
        &saw_1_gain_, saw_1_target, size);
    
    float phase = phase_;
    float next_sample = next_sample_;
    int segment = segment_;
    // Float images of (segment & 4/6/7), refreshed only when the segment moves.
    float seg_4 = static_cast<float>(segment & 4);
    float seg_6 = static_cast<float>(segment & 6);
    float seg_7 = static_cast<float>(segment & 7);
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;
  
      const float frequency = fm.Next();
      const float saw_8_gain = saw_8_gain_modulation.Next();
      const float saw_4_gain = saw_4_gain_modulation.Next();
      const float saw_2_gain = saw_2_gain_modulation.Next();
      const float saw_1_gain = saw_1_gain_modulation.Next();

      phase += frequency;
      int next_segment = static_cast<int>(phase);
      if (next_segment != segment) {
        // Discontinuity, in the doubled (scaled) domain.
        float discontinuity = 0.0f;
        if (next_segment == 8) {
          phase -= 8.0f;
          next_segment -= 8;
          discontinuity -= saw_8_gain * 8.0f;
        }
        if ((next_segment & 3) == 0) {
          discontinuity -= saw_4_gain * 4.0f;
        }
        if ((next_segment & 1) == 0) {
          discontinuity -= saw_2_gain * 2.0f;
        }
        discontinuity -= saw_1_gain;
        if (discontinuity != 0.0f) {
          float fraction = phase - static_cast<float>(next_segment);
          float t = fraction / frequency;
          this_sample += stmlib::ThisBlepSample(t) * discontinuity;
          next_sample += stmlib::NextBlepSample(t) * discontinuity;
        }
        seg_4 = static_cast<float>(next_segment & 4);
        seg_6 = static_cast<float>(next_segment & 6);
        seg_7 = static_cast<float>(next_segment & 7);
        segment = next_segment;
      }
      
      next_sample += (phase - 4.0f) * saw_8_gain;
      next_sample += (phase - seg_4 - 2.0f) * saw_4_gain;
      // Pin the grouping the unscaled code was compiled to under relaxed FP.
      STRING_SYNTH_ORDER(next_sample);
      next_sample += (phase - seg_6 - 1.0f) * saw_2_gain;
      next_sample += (phase - seg_7 - 0.5f) * saw_1_gain;
      *out++ += this_sample;
    }
    next_sample_ = next_sample;
    phase_ = phase;
    segment_ = segment;
  }

  static inline bool Near(float target, float state) {
    float d = target - state;
    if (d < 0.0f) d = -d;
    float a = target < 0.0f ? -target : target;
    return d <= 3.0e-7f * a + 1.0e-10f;
  }

  // Block with steady controls: frequency and the four gains are constants.
  __attribute__((noinline)) void RenderSteady(float* out, size_t size) {
    float phase = phase_;
    float next_sample = next_sample_;
    int segment = segment_;
    // Float images of (segment & 4/6/7), refreshed only when the segment moves.
    float seg_4 = static_cast<float>(segment & 4);
    float seg_6 = static_cast<float>(segment & 6);
    float seg_7 = static_cast<float>(segment & 7);
    const float frequency = frequency_;
    const float saw_8_gain = saw_8_gain_;
    const float saw_4_gain = saw_4_gain_;
    const float saw_2_gain = saw_2_gain_;
    const float saw_1_gain = saw_1_gain_;
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;
  

      phase += frequency;
      int next_segment = static_cast<int>(phase);
      if (next_segment != segment) {
        // Discontinuity, in the doubled (scaled) domain.
        float discontinuity = 0.0f;
        if (next_segment == 8) {
          phase -= 8.0f;
          next_segment -= 8;
          discontinuity -= saw_8_gain * 8.0f;
        }
        if ((next_segment & 3) == 0) {
          discontinuity -= saw_4_gain * 4.0f;
        }
        if ((next_segment & 1) == 0) {
          discontinuity -= saw_2_gain * 2.0f;
        }
        discontinuity -= saw_1_gain;
        if (discontinuity != 0.0f) {
          float fraction = phase - static_cast<float>(next_segment);
          float t = fraction / frequency;
          this_sample += stmlib::ThisBlepSample(t) * discontinuity;
          next_sample += stmlib::NextBlepSample(t) * discontinuity;
        }
        seg_4 = static_cast<float>(next_segment & 4);
        seg_6 = static_cast<float>(next_segment & 6);
        seg_7 = static_cast<float>(next_segment & 7);
        segment = next_segment;
      }
      
      next_sample += (phase - 4.0f) * saw_8_gain;
      next_sample += (phase - seg_4 - 2.0f) * saw_4_gain;
      // Pin the grouping the unscaled code was compiled to under relaxed FP.
      STRING_SYNTH_ORDER(next_sample);
      next_sample += (phase - seg_6 - 1.0f) * saw_2_gain;
      next_sample += (phase - seg_7 - 0.5f) * saw_1_gain;
      *out++ += this_sample;
    }
    next_sample_ = next_sample;
    phase_ = phase;
    segment_ = segment;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;
  int segment_;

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
