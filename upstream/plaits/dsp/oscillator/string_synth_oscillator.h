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
    carry_ = 0.0f;
    
    frequency_ = 0.001f;
    levels_ = Levels();
  }

  // The sum of the four saws is a line that rises by level per unit of phase,
  // with a step down on each of the eight edges of a period. The steps only
  // have four heights: one for the odd edges, one for the second and sixth,
  // one for the fourth and one for the last. The eight add up to 8 * level,
  // which gives the last height.
  struct Levels {
    float height[3];
    float level;

    inline float Height(int edge) const {
      return edge == 8
          ? 8.0f * level - 4.0f * height[0] - 2.0f * height[1] - height[2]
          : height[__builtin_ctz(edge)];
    }
  };
  
  // The notes share a registration but have different gains. Shifting
  // by octaves slides the lower three coefficients down the array. The
  // last saw has no paired square above it, so save its three possible
  // shifted coefficients separately.
  struct Drawbars {
    Levels levels;
    float saw[3];
    float top[3];

    // The saws have gains of 0.25, 0.5, 1 and 2 times these coefficients.
    static inline void SetLevels(
        float saw_8, float saw_4, float saw_2, float saw_1, Levels* levels) {
      levels->height[0] = 2.0f * saw_1;
      levels->height[1] = 2.0f * (saw_1 + saw_2);
      levels->height[2] = 2.0f * (saw_1 + saw_2 + saw_4);
      levels->level = 0.25f * saw_8 + 0.5f * saw_4 + saw_2 + 2.0f * saw_1;
    }

    __attribute__((always_inline)) inline void Interpolate(
        float index, const float table[][6]) {
      MAKE_INTEGRAL_FRACTIONAL(index);
      float registration[6];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
      for (int i = 0; i < 6; ++i) {
        float a = table[index_integral][i];
        float b = table[index_integral + 1][i];
        registration[i] = a + (b - a) * index_fractional;
      }
      top[0] = registration[4] - registration[3];
      top[1] = registration[2] - registration[1];
      top[2] = registration[0];
      saw[0] = registration[0] + 2.0f * registration[1];
      saw[1] = top[1] + 2.0f * registration[3];
      saw[2] = top[0] + 2.0f * registration[5];
      SetLevels(saw[0], saw[1], saw[2], -registration[5], &levels);
    }

    // The levels one to three octaves down.
    __attribute__((noinline)) void Shift(int octaves, Levels* shifted) const {
      SetLevels(0.0f, octaves == 1 ? saw[0] : 0.0f,
                octaves == 1 ? saw[1] : octaves == 2 ? saw[0] : 0.0f,
                top[octaves - 1], shifted);
    }
  };

  // Adds a set of voices to two outputs, which must hold silence. Voice i
  // sounds when bit i of voice_mask is set, on aux when bit i of aux_mask is.
  // The caller gives each voice's pitch and gain. Without drawbars the voices
  // continue with their stored pitch and gains.
  //
  // Returns true when all pitches and gains already hold their targets.
  // Rendering without drawbars then gives the same result while they stay.
  //
  // Between two edges a voice is a line, or a parabola while its gains move,
  // and an edge only adds a step. The voices of an output therefore share one
  // running sum. Each voice adds its start and slope to the sum and leaves the
  // differences its edges make in the output buffer. A last pass over the
  // buffer sums them, whatever the number of voices.
  static __attribute__((noinline)) bool RenderVoices(
      StringSynthOscillator* voice, uint32_t voice_mask, uint32_t aux_mask,
      const float* frequency, const float* gain, const Drawbars* drawbars,
      float* __restrict out, float* __restrict aux, size_t size) {
    Line lines[2] = {};
    uint32_t changed = 0;
    const float per_frame = 1.0f / static_cast<float>(
        static_cast<int32_t>(size));
    const uint32_t sides = (voice_mask & ~aux_mask ? 1 : 0) |
        (voice_mask & aux_mask ? 2 : 0);
    for (int i = 0; voice_mask; ++i, voice_mask >>= 1, aux_mask >>= 1) {
      if (!(voice_mask & 1)) continue;
      changed |= voice[i].Accumulate(
          drawbars, drawbars ? frequency[i] : 0.0f, drawbars ? gain[i] : 0.0f,
          per_frame, &lines[aux_mask & 1], aux_mask & 1 ? aux : out, size);
    }
    for (int side = 0; side < 2; ++side) {
      if (!(sides >> side & 1)) continue;
      float* destination = side ? aux : out;
      const Line& line = lines[side];
      if (!drawbars) {
        const float slope = line.slope;
        float value = line.value - slope;
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
        for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
          value += destination[i] + slope;
          destination[i] = value;
        }
      } else {
        // With gains ramping over N frames the sample at i is
        // value + i * (slope + (next_value - value)/N) + i*i * bend.
        // Integrate its second differences, starting one frame before i=0.
        const float bend = (line.next_slope - line.slope) * per_frame;
        const float curve = 2.0f * bend;
        float slope = line.slope +
            (line.next_value - line.value) * per_frame - bend;
        float value = line.value - slope;
        slope -= curve;
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
        for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
          slope += destination[i] + curve;
          value += slope;
          destination[i] = value;
        }
      }
    }
    return !changed;
  }

 private:
  // The sum of the voices of an output at the first frame and its slope, with
  // the gains the voices have there and with those they have a block later.
  struct Line { float value, slope, next_value, next_slope; };

  // Phase and samples until the end of the block, see Advance.
  struct Clock {
    float phase, end, frequency, inverse;
    int32_t left;
  };

  // The height of the saws at a phase of the given segment.
  static __attribute__((always_inline)) inline float Value(
      const Levels& g, const float* c, float phase) {
    return (phase - 4.0f) * g.level +
        (c[0] * g.height[0] + c[1] * g.height[1] + c[2] * g.height[2]);
  }

  // Step until the frame that crosses the end of the segment. False if the
  // block ends first.
  //
  // Each segment above 0.5 lies in one binade. Measure the rounded
  // increment after the first addition, which resolves a possible tie.
  // If the starting phase is below 0.5 even that first addition can cross
  // a binade boundary, so use individual additions throughout. Leave
  // room for rounding up to kMaxRunSize increments before the edge.
  static __attribute__((always_inline)) inline bool Advance(Clock* clock) {
    const float frequency = clock->frequency;
    const float end = clock->end;
    float phase = RoundedSum(clock->phase, frequency);
    int32_t left = clock->left;
    const float room = end - phase - 0.0002f;
    if (__builtin_expect(clock->phase >= 0.5f && room > 0.0f, 1)) {
      int32_t n = static_cast<int32_t>(room * clock->inverse);
      if (n >= left) n = left - 1;
      left -= n;
      const float step = RoundedSum(phase, frequency) - phase;
      phase += step * static_cast<float>(n);
    }
    while (phase < end && --left) {
      phase = RoundedSum(phase, frequency);
    }
    clock->phase = phase;
    clock->left = left;
    return left != 0;
  }

  // Fixed pitches share a running sum. A pitch ramp contributes its
  // sample differences to the same buffer via Glide.
  __attribute__((always_inline)) inline uint32_t Accumulate(
      const Drawbars* drawbars, float frequency, float gain, float per_frame,
      Line* line, float* out, size_t size) {
    const Levels from = levels_;
    Levels to;
    uint32_t changed = 0;
    if (drawbars) {
      frequency *= 8.0f;

      // Shift high notes down an octave at a time, moving the
      // registration up by the same amount.
      const Levels* source = &drawbars->levels;
      Levels shifted;
      if (__builtin_expect(frequency > 0.5f, 0)) {
        int octaves = 0;
        do {
          ++octaves;
          frequency *= 0.5f;
        } while (frequency > 0.5f);
        // Frequency is just too high.
        if (octaves >= 4) return 1;
        drawbars->Shift(octaves, &shifted);
        source = &shifted;
      }

      to.height[0] = source->height[0] * gain;
      to.height[1] = source->height[1] * gain;
      to.height[2] = source->height[2] * gain;
      to.level = source->level * gain;
      levels_ = to;
      changed =
          (FloatBits(to.height[0]) ^ FloatBits(from.height[0])) |
          (FloatBits(to.height[1]) ^ FloatBits(from.height[1])) |
          (FloatBits(to.height[2]) ^ FloatBits(from.height[2])) |
          (FloatBits(to.level) ^ FloatBits(from.level));

      if (__builtin_expect(frequency != frequency_, 0)) {
        const float step = (frequency - frequency_) /
            static_cast<float>(static_cast<int32_t>(size));
        if (RoundedSum(frequency_, step) != frequency_) {
          Glide(from, per_frame, step, out, size);
          return 1;
        }
      }
    }

    int segment = static_cast<int>(phase_);
    const float* c = Offsets(segment);
    line->value += Value(from, c, phase_);
    int wraps = 0;
    if (drawbars) {
      line->next_value += Value(to, c, phase_);

    }

    // An edge on the last frame of the previous block corrects frame 0.
    const float carry = carry_;
    if (__builtin_expect(carry != 0.0f, 0)) {
      out[0] += carry;
      if (size > 1) out[1] -= drawbars ? 2.0f * carry : carry;
      if (drawbars && size > 2) out[2] += carry;
      carry_ = 0.0f;
    }

    Clock clock = { phase_, static_cast<float>(segment + 1), frequency_,
        1.0f / frequency_, static_cast<int32_t>(size) };
    float* const stop = out + size;
    while (Advance(&clock)) {
      ++segment;
      const float t = (clock.phase - clock.end) * clock.inverse;
      clock.end += 1.0f;
      float height = from.Height(segment);
      float change = 0.0f;
      if (drawbars) {
        change = (to.Height(segment) - height) * per_frame;
        height += change * static_cast<float>(
            static_cast<int32_t>(size) - clock.left + 1);
      }
      if (segment == 8) {
        segment = 0;
        clock.phase -= 8.0f;
        ++wraps;
        clock.end = 1.0f;
      }
      const float first = stmlib::ThisBlepSample(t) * height;
      const float next = stmlib::NextBlepSample(t) * height;
      // The corrections are -first, -next - height, -height - change,
      // -height - 2 * change... Store first or second differences.
      float* at = stop - clock.left;
      const float second = first - next - height;
      at[0] -= first;
      if (drawbars) {
        if (clock.left > 1) at[1] += second + first;
        if (clock.left > 2) at[2] += next - second - change;
        if (clock.left > 3) at[3] -= next;
      } else {
        if (clock.left > 1) at[1] += second;
        if (clock.left > 2) at[2] += next;
      }
      if (!--clock.left) {
        carry_ = -next;
        break;
      }
    }
    // Follow the mean of the rounded phase steps over this run. The
    // exact edge positions still come from the phase clock above.
    const float step = (clock.phase - phase_ + static_cast<float>(wraps * 8)) * per_frame;
    line->slope += step * from.level;
    if (drawbars) line->next_slope += step * to.level;
    phase_ = clock.phase;
    return changed;
  }

  // A new pitch lasts one block. Render it one frame at a time.
  __attribute__((noinline)) void Glide(
      const Levels& from, float per_frame, float step,
      float* out, size_t size) {
    float frequency = frequency_;
    float phase = phase_;
    int segment = static_cast<int>(phase);
    const float* c = Offsets(segment);
    const float level_step = (levels_.level - from.level) * per_frame;
    float level = from.level;
    float offset = Value(from, c, 0.0f);
    float offset_step = (Value(levels_, c, 0.0f) - offset) * per_frame;
    float next = phase * level + offset + carry_;
    float last = 0.0f, slope = 0.0f;
    for (size_t i = 0; i < size; ++i) {
      frequency = RoundedSum(frequency, step);
      phase = RoundedSum(phase, frequency);
      level += level_step;
      offset += offset_step;
      float value = next;
      float carry = 0.0f;
      const float end = static_cast<float>(segment + 1);
      if (phase >= end) {
        ++segment;
        const float t = (phase - end) / frequency;
        float height = from.Height(segment);
        const float change = (levels_.Height(segment) - height) * per_frame;
        height += change * static_cast<float>(static_cast<int32_t>(i + 1));
        value -= stmlib::ThisBlepSample(t) * height;
        carry = -stmlib::NextBlepSample(t) * height;
        offset -= height;
        offset_step -= change;
        if (segment == 8) {
          segment = 0;
          phase -= 8.0f;
          offset += 8.0f * level;
          offset_step += 8.0f * level_step;
        }
      }
      next = phase * level + offset + carry;
      carry_ = carry;
      const float difference = value - last;
      out[i] += difference - slope;
      last = value;
      slope = difference;
    }
    frequency_ = frequency;
    phase_ = phase;
  }

  static inline const float* Offsets(int segment) {
    // How much of each height the line has yet to drop, or has dropped, at
    // the middle of the period.
    static constexpr float offsets[8][3] = {
      { 2, 1, 0.5f }, { 1, 1, 0.5f }, { 1, 0, 0.5f }, { 0, 0, 0.5f },
      { 0, 0, -0.5f }, { -1, 0, -0.5f }, { -1, -1, -0.5f }, { -2, -1, -0.5f }
    };
    return offsets[segment];
  }

  // Oscillator state.
  float phase_;
  // What the last edge leaves for the first frame of the next block.
  float carry_;

  // For interpolation of parameters.
  float frequency_;
  Levels levels_;

  DISALLOW_COPY_AND_ASSIGN(StringSynthOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
