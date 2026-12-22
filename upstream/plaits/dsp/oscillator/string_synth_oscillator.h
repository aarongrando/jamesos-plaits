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
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/linear_run.h"

namespace plaits {

class StringSynthOscillator {
 public:
  StringSynthOscillator() { }
  ~StringSynthOscillator() { }
  
  inline void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    
    frequency_ = 0.001f;
    gains_ = Gains();
  }
  
  // The notes share a registration but have different gains. Shifting
  // by octaves slides the lower three coefficients down the array. The
  // last saw has no paired square above it, so save its three possible
  // shifted coefficients separately.
  struct Drawbars {
    float saw[4];
    float top[3];

    inline void Set(const float* registration) {
      top[0] = registration[4] - registration[3];
      top[1] = registration[2] - registration[1];
      top[2] = registration[0];
      saw[0] = (registration[0] + 2.0f * registration[1]);
      saw[1] = (registration[2] - registration[1] + 2.0f * registration[3]);
      saw[2] = (registration[4] - registration[3] + 2.0f * registration[5]);
      saw[3] = (registration[6] - registration[5]);
    }

    __attribute__((noinline)) void Interpolate(
        float index, const float table[][6]) {
      MAKE_INTEGRAL_FRACTIONAL(index);
      float registration[7];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
      for (int i = 0; i < 6; ++i) {
        float a = table[index_integral][i];
        float b = table[index_integral + 1][i];
        registration[i] = a + (b - a) * index_fractional;
      }
      registration[6] = 0.0f;
      Set(registration);
    }
  };

  inline void Render(
      float frequency,
      const float* registration,
      float gain,
      float* out,
      size_t size) {
    Drawbars drawbars;
    drawbars.Set(registration);
    RenderPrepared(frequency, &drawbars, gain, out, size);
  }

  // Continue with the stored pitch and gains.
  inline void RenderSettled(float* out, size_t size) {
    RenderRuns<false>(NULL, out, size);
  }

  // Returns true when the pitch and all gains already hold their targets.
  // RenderSettled then gives the same result for as long as they stay.
  __attribute__((noinline)) inline bool RenderPrepared(
      float frequency, const Drawbars* drawbars, float gain,
      float* out, size_t size) {
    frequency *= 8.0f;
    
    // Deal with very high frequencies by shifting everything 1 or 2 octave
    // down: Instead of playing the 1st harmonic of a 8kHz wave, we play the
    // second harmonic of a 4kHz wave.
    size_t shift = 0;
    while (__builtin_expect(frequency > 0.5f, 0)) {
      shift += 2;
      frequency *= 0.5f;
    }
    // Frequency is just too high.
    if (shift >= 8) {
      return false;
    }
    
    Drawbars shifted;
    if (shift) {
      shifted.saw[0] = 0.0f;
      shifted.saw[1] = shifted.saw[2] = 0.0f;
      if (shift == 2) {
        shifted.saw[1] = drawbars->saw[0];
        shifted.saw[2] = drawbars->saw[1];
      } else if (shift == 4) {
        shifted.saw[2] = drawbars->saw[0];
      }
      shifted.saw[3] = drawbars->top[(shift >> 1) - 1];
      drawbars = &shifted;
    }

    // The gain state is kept pre-scaled by powers of two (saw_8 * 0.25,
    // saw_4 * 0.5, saw_2 * 1, saw_1 * 2) so that the per-sample multiplications
    // by 0.125, 0.25, 0.5 and the final 2.0 vanish.
    Gains target;
    target.saw_8 = drawbars->saw[0] * gain * 0.25f;
    target.saw_4 = drawbars->saw[1] * gain * 0.5f;
    target.saw_2 = drawbars->saw[2] * gain;
    target.saw_1 = drawbars->saw[3] * gain * 2.0f;
    const float per_frame = 1.0f / static_cast<float>(size);
    Gains steps;
    steps.saw_8 = (target.saw_8 - gains_.saw_8) * per_frame;
    steps.saw_4 = (target.saw_4 - gains_.saw_4) * per_frame;
    steps.saw_2 = (target.saw_2 - gains_.saw_2) * per_frame;
    steps.saw_1 = (target.saw_1 - gains_.saw_1) * per_frame;
    const bool still = steps.saw_8 == 0.0f && steps.saw_4 == 0.0f &&
        steps.saw_2 == 0.0f && steps.saw_1 == 0.0f;

    const float step = (frequency - frequency_) / static_cast<float>(size);
    const bool moving = RoundedSum(frequency_, step) != frequency_;
    if (moving) {
      // A new pitch lasts one block. Render it one sample at a time.
      do {
        frequency_ += step;
        RenderRuns<true>(&steps, out++, 1);
      } while (--size);
    } else if (still) {
      RenderRuns<false>(NULL, out, size);
    } else {
      RenderRuns<true>(&steps, out, size);
    }
    gains_ = target;
    return still && !moving;
  }

 private:
  struct Gains { float saw_8, saw_4, saw_2, saw_1; };

  // Each saw is (phase - center) * gain. Their sum is phase * level - moment,
  // with the level the sum of the gains and the moment that of the gains times
  // the centers. Both are straight lines between two edges, and an edge moves
  // the moment by the height of the step in the output.
  template<bool moving>
  __attribute__((noinline)) void RenderRuns(
      const Gains* steps, float* out, size_t size) {
    const float frequency = frequency_;
    float phase = phase_;
    float next_sample = next_sample_;
    // The wrapped phase already contains the current segment.
    int segment = static_cast<int>(phase);
    float end = static_cast<float>(segment + 1);
    const Centers& c = CenterTable()[segment];
    const auto sum = [](const Gains& g) __attribute__((always_inline)) {
      return g.saw_8 + g.saw_4 + g.saw_2 + g.saw_1;
    };
    const auto product = [&](const Gains& g) __attribute__((always_inline)) {
      return 4.0f * g.saw_8 + c.saw_4 * g.saw_4 + c.saw_2 * g.saw_2 +
          c.saw_1 * g.saw_1;
    };
    float level = sum(gains_);
    float moment = product(gains_);
    float level_step = moving ? sum(*steps) : 0.0f;
    float moment_step = moving ? product(*steps) : 0.0f;
    const float* const stop = out + size;

    do {
      if (!moving) {
        const size_t left = static_cast<size_t>(stop - out);
        const float room = (end - 0.0001f - phase) / frequency;
        const float run = FiniteMin(
            room, static_cast<float>(static_cast<int32_t>(left)));
        if (run >= 4.0f) {
          const size_t n = static_cast<size_t>(static_cast<int32_t>(run));
          const float first = *out + next_sample;
          phase = RenderLine<true>(
              phase, frequency, 0.0f, level, -moment, out, n);
          *out = first;
          out += n;
          next_sample = phase * level - moment;
          continue;
        }
      }
      do {
        phase += frequency;
        if (moving) {
          level += level_step;
          moment += moment_step;
        }
        if (__builtin_expect(phase >= end, 0)) break;
        *out++ += next_sample;
        next_sample = phase * level - moment;
      } while (out != stop);
      if (phase < end) break;

      // The phase advances by at most half a segment (plus rounding), so an
      // edge always leads into the adjacent one. On odd edges only the top
      // octave changes. Every fourth edge also affects the 4-foot saw, every
      // eighth the 8-foot.
      ++segment;
      const auto height = [&](const Gains& g) __attribute__((always_inline)) {
        float x = g.saw_1;
        if (!(segment & 1)) {
          x += g.saw_2 * 2.0f;
          if (!(segment & 3)) {
            x += g.saw_4 * 4.0f;
            if (segment == 8) x += g.saw_8 * 8.0f;
          }
        }
        return x;
      };
      float step = height(gains_);
      if (moving) {
        const float change = height(*steps);
        step += change * static_cast<float>(
            static_cast<int32_t>(size - (stop - out) + 1));
        moment_step += change;
      }
      moment += step;
      const float t = (phase - end) / frequency;
      *out++ += next_sample - stmlib::ThisBlepSample(t) * step;
      end += 1.0f;
      if (segment == 8) {
        segment = 0;
        phase -= 8.0f;
        end = 1.0f;
        moment -= 8.0f * level;
        if (moving) moment_step -= 8.0f * level_step;
      }
      next_sample = phase * level - moment - stmlib::NextBlepSample(t) * step;
    } while (out != stop);
    phase_ = phase;
    next_sample_ = next_sample;
    if (moving) {
      const float n = static_cast<float>(static_cast<int32_t>(size));
      gains_.saw_8 += steps->saw_8 * n;
      gains_.saw_4 += steps->saw_4 * n;
      gains_.saw_2 += steps->saw_2 * n;
      gains_.saw_1 += steps->saw_1 * n;
    }
  }

  struct Centers { float saw_4, saw_2, saw_1; };
  static inline const Centers* CenterTable() {
    // For segment i the midpoints of the three upper saws are (i & 4) + 2,
    // (i & 6) + 1 and i + 0.5. The 8-foot saw's is always 4.
    static constexpr Centers centers[8] = {
      { 2, 1, 0.5f }, { 2, 1, 1.5f }, { 2, 3, 2.5f }, { 2, 3, 3.5f },
      { 6, 5, 4.5f }, { 6, 5, 5.5f }, { 6, 7, 6.5f }, { 6, 7, 7.5f }
    };
    return centers;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;

  // For interpolation of parameters.
  float frequency_;
  Gains gains_;

  DISALLOW_COPY_AND_ASSIGN(StringSynthOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
