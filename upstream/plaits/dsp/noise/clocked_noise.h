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

  // Write the noise times gain. The caller has limited the frequency to
  // between 0 and 1, and holds the state of the random sequence.
  __attribute__((always_inline)) void Render(
      bool sync, float frequency, float gain, float* out, size_t size,
      uint32_t* state) {
    
    const float previous = frequency_;
    const float increment = (frequency - previous) / static_cast<float>(size);
    float f = previous;

    float next_sample = next_sample_;
    float sample = sample_;
    // Phase and RNG state are block-local: members would be loaded and stored
    // every sample because the output may alias them. The LCG is
    // Random::GetWord()'s, so the stream is unchanged.
    float phase = phase_;
    uint32_t random_state = *state;
    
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
      // A frequency which an addition leaves alone will not move at all.
      const float held = sample * gain;
      out[0] = next_sample * gain;
      next_sample = sample;
      if (__builtin_expect(f + increment == f, 1)) {
        phase = Hold<false>(phase, &f, increment, held, out);
      } else {
        phase = Hold<true>(phase, &f, increment, held, out);
      }
      for (size_t i = 0; i < 12; ++i) {
        random_state = random_state * 1664525u + 1013904223u;
      }
    } else if (size <= 24 && previous < 0.24999f && frequency < 0.24999f) {
      while (size--) {
        f += increment;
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
        *out++ = this_sample * gain;
      }
    } else {
      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;

        f += increment;
        random_state = random_state * 1664525L + 1013904223L;
        const float raw_sample =
            static_cast<float>(random_state) / 4294967296.0f * 2.0f - 1.0f;
        float raw_amount = 4.0f * (f - 0.25f);
        raw_amount = FiniteClamp(raw_amount, 0.0f, 1.0f);

        phase += f;

        if (phase >= 1.0f) {
          phase -= 1.0f;
          float t = phase / f;
          float new_sample = raw_sample;
          float discontinuity = new_sample - sample;
          this_sample += discontinuity * stmlib::ThisBlepSample(t);
          next_sample += discontinuity * stmlib::NextBlepSample(t);
          sample = new_sample;
        }
        next_sample += sample;
        *out++ =
            (this_sample + raw_amount * (raw_sample - this_sample)) * gain;
      }
    }
    next_sample_ = next_sample;
    sample_ = sample;
    phase_ = phase;
    frequency_ = f;
    *state = random_state;
  }
  
 private:
  // Take twelve steps of the phase, and hold the output from the second frame.
  template<bool moving>
  static inline __attribute__((always_inline)) float Hold(
      float phase, float* frequency, float increment, float held, float* out) {
    float f = *frequency;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Each # pairs a store with an addition.
    register float* o __asm__("r1") = out + 1;
    register float sample __asm__("r3") = held;
#define FM1_NOISE_STORE " #\n [%[o]++=4] = %[sample]\n"
#define FM1_NOISE_HOLD(FIRST, NEXT) \
    __asm__ volatile( \
        FIRST NEXT NEXT NEXT NEXT NEXT NEXT NEXT NEXT NEXT NEXT NEXT \
        : [phase] "+r"(phase), [f] "+r"(f), [o] "+r"(o) \
        : [increment] "r"(increment), [sample] "r"(sample) \
        : "memory")
#define FM1_NOISE_PHASE "%[phase] = %[phase] + %[f] (f)"
#define FM1_NOISE_MOVE "%[f] = %[f] + %[increment] (f)"
    if (moving) {
      FM1_NOISE_HOLD(FM1_NOISE_MOVE "\n" FM1_NOISE_PHASE "\n",
                     FM1_NOISE_MOVE FM1_NOISE_STORE FM1_NOISE_PHASE "\n");
    } else {
      FM1_NOISE_HOLD(FM1_NOISE_PHASE "\n",
                     FM1_NOISE_PHASE FM1_NOISE_STORE);
    }
#undef FM1_NOISE_MOVE
#undef FM1_NOISE_PHASE
#undef FM1_NOISE_HOLD
#undef FM1_NOISE_STORE
#else
    for (size_t i = 0; i < 12; ++i) {
      if (moving) f += increment;
      phase += f;
      if (i) out[i] = held;
    }
#endif
    *frequency = f;
    return phase;
  }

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
