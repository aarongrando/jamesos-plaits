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
// Noise processed by a sample and hold running at a target frequency.

#ifndef PLAITS_DSP_NOISE_CLOCKED_NOISE_H_
#define PLAITS_DSP_NOISE_CLOCKED_NOISE_H_

#include "plaits/dsp/dsp.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"
#include "stmlib/utils/random.h"

namespace plaits {

class ClockedNoise {
 public:
  ClockedNoise() { }
  ~ClockedNoise() { }
  
  void Init() {
    phase_ = 0.0f;
    sample_ = 0.0f;
    next_sample_ = 0.0f;
    frequency_ = 0.001f;
  }

  __attribute__((always_inline)) void Render(
      bool sync, float frequency, float* out, size_t size) {
    frequency = FiniteClamp(frequency, 0.0f, 1.0f);
    
    const float previous = frequency_;
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);

    float next_sample = next_sample_;
    float sample = sample_;
    // Phase and RNG state are block-local: members and the shared RNG table
    // would be loaded and stored every sample because the output may alias
    // them. The LCG is Random::GetWord()'s, so the stream is unchanged.
    float phase = phase_;
    uint32_t random_state = stmlib::Random::state();
    
    if (sync) {
      phase = 1.0f;
    }

    // Below 1/4 of the sample rate the raw input is absent. Keep
    // the random stream advancing, converting only on a clock edge.
    // Leave margin for rounding over the 24 interpolation steps.
    if (__builtin_expect(
            size == 12 &&
            phase + 12.0f * FiniteMax(frequency, previous) <
                0.9999f, 1)) {
      // No clock edge and no raw component. The margin covers rounding of
      // twelve frequency and phase updates. Keep the additions in order.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 0; i < 12; ++i) {
        phase += fm.Next();
        *out++ = next_sample;
        next_sample = sample;
        random_state = random_state * 1664525u + 1013904223u;
      }
    } else if (size <= 24 && previous < 0.24999f && frequency < 0.24999f) {
      while (size--) {
        const float f = fm.Next();
        random_state = random_state * 1664525u + 1013904223u;
        phase += f;
        float this_sample = next_sample;
        next_sample = sample;
        if (phase >= 1.0f) {
          phase -= 1.0f;
          const float t = phase / f;
          const float raw = static_cast<float>(random_state) /
              4294967296.0f * 2.0f - 1.0f;
          const float discontinuity = raw - sample;
          sample = raw;
          this_sample += discontinuity * stmlib::ThisBlepSample(t);
          next_sample = sample + discontinuity * stmlib::NextBlepSample(t);
        }
        *out++ = this_sample;
      }
    } else {
      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;

        const float frequency = fm.Next();
        random_state = random_state * 1664525L + 1013904223L;
        const float raw_sample =
            static_cast<float>(random_state) / 4294967296.0f * 2.0f - 1.0f;
        float raw_amount = 4.0f * (frequency - 0.25f);
        raw_amount = FiniteClamp(raw_amount, 0.0f, 1.0f);

        phase += frequency;

        if (phase >= 1.0f) {
          phase -= 1.0f;
          float t = phase / frequency;
          float new_sample = raw_sample;
          float discontinuity = new_sample - sample;
          this_sample += discontinuity * stmlib::ThisBlepSample(t);
          next_sample += discontinuity * stmlib::NextBlepSample(t);
          sample = new_sample;
        }
        next_sample += sample;
        *out++ = this_sample + raw_amount * (raw_sample - this_sample);
      }
    }
    next_sample_ = next_sample;
    sample_ = sample;
    phase_ = phase;
    stmlib::Random::Seed(random_state);
  }
  
 private:
  // Oscillator state.
  float phase_;
  float sample_;
  float next_sample_;

  // For interpolation of parameters.
  float frequency_;
  
  DISALLOW_COPY_AND_ASSIGN(ClockedNoise);
};

}  // namespace plaits

#endif  // PLAITS_DSP_NOISE_CLOCKED_NOISE_H_
