// Copyright 2014 Emilie Gillet.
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
// Ensemble FX.

#ifndef PLAITS_DSP_FX_ENSEMBLE_H_
#define PLAITS_DSP_FX_ENSEMBLE_H_

#include "stmlib/stmlib.h"

#include "stmlib/dsp/dsp.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/dsp/fx/fx_engine.h"
#include "plaits/resources.h"

namespace plaits {

class Ensemble {
 public:
  typedef FxEngine<1024, FORMAT_32_BIT> E;
  
  Ensemble() { }
  ~Ensemble() { }
  
  void Init(E::T* buffer) {
    buffer_ = buffer;
    write_ptr_ = 0;
    phase_1_ = 0;
    phase_2_ = 0;
  }
  
  void Reset() {
    std::fill(&buffer_[0], &buffer_[kSize], 0);
    write_ptr_ = 0;
  }
  
  void Process(float* left, float* right, size_t size) {
    // Two 511-sample delay lines in one 1024-sample ring: left at base 0,
    // right at base 512. Same arithmetic, in the same order, as the
    // FxEngine/Context formulation (including the multiplications by 0.0f that
    // fix the sign of zero), without the unused LFO stepping.
    float* const buffer = buffer_;
    uint32_t write_ptr = static_cast<uint32_t>(write_ptr_);
    
    const float dry_amount = 1.0f - amount_ * 0.5f;
    const float a = depth_ * 160.0f;
    const float b = depth_ * 16.0f;
    while (size) {
      phase_1_ += kSlowStep;
      phase_2_ += kFastStep;
      // Keep fast lookups first to preserve the stock relaxed-FP offset grouping.
      float fast_0 = SineRaw(phase_2_);
      float fast_120 = SineRaw(phase_2_ + kOneThird);
      float fast_240 = SineRaw(phase_2_ + kTwoThirds);
      float slow_0 = SineRaw(phase_1_);
      float slow_120 = SineRaw(phase_1_ + kOneThird);
      float slow_240 = SineRaw(phase_1_ + kTwoThirds);
      
      const float offset_1 = (slow_0 * a + fast_0 * b) + 192;
      const float offset_2 = (slow_120 * a + fast_120 * b) + 192;
      const float offset_3 = (slow_240 * a + fast_240 * b) + 192;
      const int32_t int_1 = static_cast<int32_t>(offset_1);
      const int32_t int_2 = static_cast<int32_t>(offset_2);
      const int32_t int_3 = static_cast<int32_t>(offset_3);
      const float frac_1 = offset_1 - static_cast<float>(int_1);
      const float frac_2 = offset_2 - static_cast<float>(int_2);
      const float frac_3 = offset_3 - static_cast<float>(int_3);
    
      // SineRaw reads a single table cell. Hold the three offsets for exactly
      // as long as all six lookups select their current cells.
      const size_t run = std::min(size, static_cast<size_t>(1 + std::min(
          FramesBeforeCellChange<kSlowStep>(phase_1_),
          FramesBeforeCellChange<kFastStep>(phase_2_))));
      size -= run;
      phase_1_ += (run - 1) * kSlowStep;
      phase_2_ += (run - 1) * kFastStep;
      // Split form: when no tap can read a cell that a later sample of this
      // run writes (offsets within [0, 512 - run)), do all the writes first,
      // then one loop per tap offset, then the final mix. Every value is
      // computed with the same operations in the same order; the loops only
      // keep far fewer values live at once (no register spills).
      if (run <= kMaxRun && run < 512 &&
          static_cast<uint32_t>(int_1) < 512 - run &&
          static_cast<uint32_t>(int_2) < 512 - run &&
          static_cast<uint32_t>(int_3) < 512 - run) {
        float tl[3][kMaxRun];
        float tr[3][kMaxRun];
        const uint32_t base = write_ptr - 1;
        for (size_t i = 0; i < run; ++i) {
          const uint32_t w = (base - i) & kMask;
          float acc = 0.0f;
          acc += left[i] * 1.0f;
          buffer[w] = acc;
          acc *= 0.0f;
          acc += right[i] * 1.0f;
          buffer[(w + 512) & kMask] = acc;
        }
        TapLoop(buffer, base, run, int_1, frac_1, tl[0], tr[0]);
        TapLoop(buffer, base, run, int_2, frac_2, tl[1], tr[1]);
        TapLoop(buffer, base, run, int_3, frac_3, tl[2], tr[2]);
        for (size_t i = 0; i < run; ++i) {
          const float l = left[i];
          const float r = right[i];
          float acc = 0.0f;
          acc += l * 1.0f;
          acc *= 0.0f;
          acc += r * 1.0f;
          acc *= 0.0f;
          acc += tl[0][i];
          acc += tl[1][i];
          acc += tr[2][i];
          const float wet_l = acc;
          acc *= 0.0f;
          left[i] = wet_l * amount_ + l * dry_amount;
          acc += tr[0][i];
          acc += tr[1][i];
          acc += tl[2][i];
          right[i] = acc * amount_ + r * dry_amount;
        }
        write_ptr = (base - (run - 1)) & kMask;
        left += run;
        right += run;
        continue;
      }
      for (size_t i = 0; i < run; ++i) {
        write_ptr = (write_ptr - 1) & kMask;
        const float l = *left;
        const float r = *right;
        float acc = 0.0f;

        // Sum L & R channel to send to chorus line.
        acc += l * 1.0f;
        buffer[write_ptr] = acc;
        acc *= 0.0f;
        acc += r * 1.0f;
        buffer[(write_ptr + 512) & kMask] = acc;
        acc *= 0.0f;

        // Per offset: both lines' neighbours share (p & mask) and
        // ((p + 1) & mask); the right line is the left one XOR 512.
        const uint32_t p1 = write_ptr + int_1;
        const uint32_t p2 = write_ptr + int_2;
        const uint32_t p3 = write_ptr + int_3;
        const uint32_t a1 = p1 & kMask, b1 = (p1 + 1) & kMask;
        const uint32_t a2 = p2 & kMask, b2 = (p2 + 1) & kMask;
        const uint32_t a3 = p3 & kMask, b3 = (p3 + 1) & kMask;

        acc += Lerp(buffer[a1], buffer[b1], frac_1) * 0.33f;
        acc += Lerp(buffer[a2], buffer[b2], frac_2) * 0.33f;
        acc += Lerp(buffer[a3 ^ 512], buffer[b3 ^ 512], frac_3) * 0.33f;
        const float wet_l = acc;
        acc *= 0.0f;
        *left = wet_l * amount_ + l * dry_amount;

        acc += Lerp(buffer[a1 ^ 512], buffer[b1 ^ 512], frac_1) * 0.33f;
        acc += Lerp(buffer[a2 ^ 512], buffer[b2 ^ 512], frac_2) * 0.33f;
        acc += Lerp(buffer[a3], buffer[b3], frac_3) * 0.33f;
        *right = acc * amount_ + r * dry_amount;
        left++;
        right++;
      }
    }
    write_ptr_ = static_cast<int32_t>(write_ptr);
  }
  
  inline void set_amount(float amount) {
    amount_ = amount;
  }
  
  inline void set_depth(float depth) {
    depth_ = depth;
  }
  
 private:
  static constexpr uint32_t kOneThird = 1417339207u;
  static constexpr uint32_t kTwoThirds = 2834678415u;
  static constexpr uint32_t kSlowStep = 67289u;
  static constexpr uint32_t kFastStep = 589980u;

  template<uint32_t step>
  static inline uint32_t FramesBeforeCellChange(uint32_t phase) {
    const uint32_t cell = 1u << (32 - kSineLUTBits);
    const uint32_t mask = cell - 1;
    const uint32_t first = cell - (kOneThird & mask);
    const uint32_t second = cell - (kTwoThirds & mask);
    static_assert(first < second, "ensemble phase offsets must be in cell order");
    const uint32_t fraction = phase & mask;
    const uint32_t end = fraction < first ? first
        : (fraction < second ? second : cell);
    return (end - 1 - fraction) / step;
  }

  enum { kSize = 1024, kMask = kSize - 1 };

  enum { kMaxRun = 16 };

  // Taps at one modulation offset, for both lines, for 'run' samples: each
  // product is the rounded (interpolated read * 0.33f) the mix adds.
  static inline void TapLoop(
      const float* buffer, uint32_t base, size_t run, int32_t integral,
      float fractional, float* out_l, float* out_r) {
    for (size_t i = 0; i < run; ++i) {
      const uint32_t p = ((base - i) & kMask) + integral;
      const uint32_t a = p & kMask, b = (p + 1) & kMask;
      out_l[i] = Lerp(buffer[a], buffer[b], fractional) * 0.33f;
      out_r[i] = Lerp(buffer[a ^ 512], buffer[b ^ 512], fractional) * 0.33f;
    }
  }

  static inline float Lerp(float a, float b, float fractional) {
    return a + (b - a) * fractional;
  }

  float* buffer_;
  int32_t write_ptr_;
  
  float amount_;
  float depth_;
  
  uint32_t phase_1_;
  uint32_t phase_2_;
  
  DISALLOW_COPY_AND_ASSIGN(Ensemble);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_ENSEMBLE_H_