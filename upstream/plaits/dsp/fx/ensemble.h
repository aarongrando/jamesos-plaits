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
    pos_ = 0;
    phase_1_ = 0;
    phase_2_ = 0;
  }
  
  void Reset() {
    std::fill(buffer_, buffer_ + 1024, 0.0f);
    pos_ = 0;
  }
  
  __attribute__((always_inline)) inline void Process(
      float* left, float* right, size_t size, bool with_aux = true) {
    auto copy = [](float* l, float* r, float* dest, size_t n) {
      for (size_t i = 0; i < n; ++i) {
        *dest++ = l[i];
        *dest++ = r[i];
      }
    };
    ProcessWithInput(left, right, size, with_aux, copy);
  }

  // Let the upstream filter write each stereo pair to the delay as
  // it computes the dry mix. A plain Process call uses a copy instead.
  template<class Writer>
  __attribute__((always_inline)) inline void ProcessWithInput(
      float* left, float* right, size_t size, bool with_aux, Writer writer) {
    // Write up to a block at once. The delay never reaches back more
    // than 369 frames, so a 480-frame ring leaves room for the whole
    // block without overwriting any sample needed by a pending tap.
    while (size > 32) {
      writer(left, right, buffer_ + 2 * pos_, 32);
      ProcessBlock(left, right, 32, with_aux);
      left += 32;
      right += 32;
      size -= 32;
    }
    if (size) {
      writer(left, right, buffer_ + 2 * pos_, size);
      ProcessBlock(left, right, size, with_aux);
    }
  }

 private:
  void ProcessBlock(float* __restrict left, float* __restrict right,
                    size_t size, bool with_aux) {
    // Interleave the two 480-frame delays. Both channels now share each
    // tap address, with the third tap reading the opposite channel. Depth
    // stays in [0, 1], so delays span 16..368 frames plus one for the blend.
    float* __restrict buffer = buffer_;
    uint32_t pos = pos_;
    const float amount = amount_;
    const float dry_amount = 1.0f - amount * 0.5f;
    const float slow_depth = depth_ * 160.0f;
    const float fast_depth = depth_ * 16.0f;
    // Mirror the first 32 frames in the tail of the allocated buffer. Each
    // modulation run can then read all three taps as contiguous stereo pairs.
    constexpr uint32_t period = 480;
    if (__builtin_expect(pos < 32, 0)) {
      for (size_t i = pos; i < std::min<size_t>(pos + size, 32); ++i) {
        buffer[2 * (period + i)] = buffer[2 * i];
        buffer[2 * (period + i) + 1] = buffer[2 * i + 1];
      }
    } else if (__builtin_expect(pos + size > period, 0)) {
      for (size_t i = 0; i < pos + size - period; ++i) {
        buffer[2 * i] = buffer[2 * (period + i)];
        buffer[2 * i + 1] = buffer[2 * (period + i) + 1];
      }
    }
    // With a dry mix the taps have no effect. Keep both delay
    // channels and advance the two unsigned LFO phases for re-entry.
    if (__builtin_expect(amount == 0.0f, 0)) {
      phase_1_ += size * kSlowStep;
      phase_2_ += size * kFastStep;
      pos += size;
      pos_ = pos >= period ? pos - period : pos;
      return;
    }
    // Keep the fast phase local across the stereo loop's memory barrier.
    uint32_t fast = phase_2_;
    while (size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      // A slow LFO cell spans several fast cell changes. Read its
      // three taps once, then split this interval at the fast edges.
      phase_1_ += kSlowStep;
      size_t slow_run = std::min(size, static_cast<size_t>(
          1 + FramesBeforeCellChange<kSlowStep>(phase_1_)));
      size -= slow_run;
      const auto cell = [](uint32_t phase) __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Preserve SineRaw's cell index for three scaled R3 word loads.
        uint32_t index = phase >> (32 - kSineLUTBits);
        __asm__("" : "+r"(index));
        return lut_sine[index];
#else
        return SineRaw(phase);
#endif
      };
      const float slow_0 = cell(phase_1_);
      const float slow_120 = cell(phase_1_ + kOneThird);
      const float slow_240 = cell(phase_1_ + kTwoThirds);
      phase_1_ += (slow_run - 1) * kSlowStep;
      while (slow_run) {
        fast += kFastStep;
        const float fast_0 = SineRaw(fast);
        const float fast_120 = SineRaw(fast + kOneThird);
        const float fast_240 = SineRaw(fast + kTwoThirds);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Preserve pi32v2's relaxed-FP grouping of the tap offsets and sums.
        const float mod_1 = (192.0f + fast_0 * fast_depth) + slow_0 * slow_depth;
        const float mod_2 = (192.0f + fast_120 * fast_depth) + slow_120 * slow_depth;
        const float mod_3 = (192.0f + fast_240 * fast_depth) + slow_240 * slow_depth;
#else
        const float mod_1 = slow_0 * slow_depth + fast_0 * fast_depth + 192.0f;
        const float mod_2 = slow_120 * slow_depth + fast_120 * fast_depth + 192.0f;
        const float mod_3 = slow_240 * slow_depth + fast_240 * fast_depth + 192.0f;
#endif

        // SineRaw reads a single table cell. Hold the three offsets for exactly
        // as long as all six lookups select their current cells.
        const size_t run = std::min(slow_run, static_cast<size_t>(
            1 + FramesBeforeCellChange<kFastStep>(fast)));
        slow_run -= run;
        fast += (run - 1) * kFastStep;
        MAKE_INTEGRAL_FRACTIONAL(mod_1);
        MAKE_INTEGRAL_FRACTIONAL(mod_2);
        MAKE_INTEGRAL_FRACTIONAL(mod_3);
        const auto tap = [=](int delay) {
          // Start at the older of the two samples used in interpolation.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          // Share the origin across the taps. R3 sign-extends the
          // shifted difference, adding one period only on wrap.
          int origin = int(pos) - 1;
          __asm__("" : "+r"(origin));
          int base = origin - delay;
          base += (base >> 31) & int(period);
#else
          int base = int(pos) - 1 - delay;
          if (base < 0) base += period;
#endif
          return buffer + 2 * base;
        };
        const float* t1 = tap(mod_1_integral);
        const float* t2 = tap(mod_2_integral);
        const float* t3 = tap(mod_3_integral);
        pos += run;
        if (pos >= period) pos -= period;
        // Both channels are already in the delay. The wet mix has
        // no feedback, so only compute the requested outputs.
        auto mix = [&](bool stereo) __attribute__((always_inline)) {
          for (size_t i = 0; i < run; ++i) {
            const float* b1 = t1;
            const float* b2 = t2;
            const float* b3 = t3;
            const float* a1 = t1 += 2;
            const float* a2 = t2 += 2;
            const float* a3 = t3 += 2;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
            for (int ch = 0; ch < (stereo ? 2 : 1); ++ch) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
              const float wet = (a1[ch] + a2[ch] +
                  (b1[ch] - a1[ch]) * mod_1_fractional + a3[1 - ch] +
                  (b2[ch] - a2[ch]) * mod_2_fractional +
                  (b3[1 - ch] - a3[1 - ch]) * mod_3_fractional) * 0.33f;
#else
              const float wet =
                  (a1[ch] + (b1[ch] - a1[ch]) * mod_1_fractional) * 0.33f +
                  (a2[ch] + (b2[ch] - a2[ch]) * mod_2_fractional) * 0.33f +
                  (a3[1 - ch] + (b3[1 - ch] - a3[1 - ch]) * mod_3_fractional) * 0.33f;
#endif
              float& dest = ch ? *right : *left;
              dest = wet * amount + dest * dry_amount;
            }
            ++left;
            ++right;
          }
        };
        if (__builtin_expect(with_aux, 1)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          // Use the low R3 registers for the memory slot. Each packet
          // reads both operands before either write. The first two tap
          // pointers advance four bytes per channel, while the third
          // reads the opposite channel and advances once per pair.
          // Preserve the wet sum and its two separate rounded gains.
          for (size_t i = 0; i < run; ++i) {
            float x, y, z, acc;
            __asm__ volatile(
                // Left channel. Accumulate a1+a2, then the first
                // interpolation term, a3 and the remaining two terms.
                "%0 = [%4++=4]\n"
                "%1 = [%4+4]\n"
                "%2 = [%5+8]\n"
                "%0 = %0 - %1 (f)\n"
                "%3 = %1 + %2 (f) #\n"
                "%1 = [%5++=4]\n"
                "%0 = %0 * %9 (f)\n"
                "%1 = %1 - %2 (f) #\n"
                "%2 = [%6+12]\n"
                "%3 = %3 + %0 (f) #\n"
                "%0 = [%6+4]\n"
                "%1 = %1 * %10 (f)\n"
                "%3 = %3 + %2 (f)\n"
                "%0 = %0 - %2 (f) #\n"
                "%2 = [%7+0]\n"
                "%3 = %3 + %1 (f)\n"
                "%0 = %0 * %11 (f) #\n"
                "%1 = [%4+8]\n"
                "%2 = %2 * %12 (f)\n"
                "%3 = %3 + %0 (f) #\n"
                "%0 = [%4++=4]\n"
                "%3 = %3 * %13 (f)\n"
                "%3 = %3 * %14 (f)\n"
                "%2 = %2 + %3 (f)\n"
                // Begin the right channel as the left mix is stored.
                "%0 = %0 - %1 (f) #\n"
                "[%7++=4] = %2\n"
                "%0 = %0 * %9 (f) #\n"
                "%2 = [%5+8]\n"
                "%3 = %1 + %2 (f) #\n"
                "%1 = [%5++=4]\n"
                "%3 = %3 + %0 (f) #\n"
                "%0 = [%6+0]\n"
                "%1 = %1 - %2 (f) #\n"
                "%2 = [%6+8]\n"
                "%1 = %1 * %10 (f)\n"
                "%3 = %3 + %2 (f)\n"
                "%0 = %0 - %2 (f) #\n"
                "%2 = [%8+0]\n"
                "%3 = %3 + %1 (f)\n"
                "%0 = %0 * %11 (f)\n"
                "%2 = %2 * %12 (f)\n"
                "%3 = %3 + %0 (f)\n"
                "%3 = %3 * %13 (f)\n"
                "%3 = %3 * %14 (f)\n"
                "%2 = %2 + %3 (f)\n"
                "%6 = %6 + 8 #\n"
                "[%8++=4] = %2\n"
                : "=&w"(x), "=&w"(y), "=&w"(z), "=&r"(acc),
                  "+&w"(t1), "+&w"(t2), "+&w"(t3), "+&w"(left), "+&w"(right)
                : "r"(mod_1_fractional), "r"(mod_2_fractional), "r"(mod_3_fractional),
                  "r"(dry_amount), "r"(0.33f), "r"(amount)
                : "cc", "memory");
          }
#else
          mix(true);
#endif
        } else {
          mix(false);
        }
      }
    }
    phase_2_ = fast;
    pos_ = pos;
  }

 public:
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
    static_assert(kFastStep >= first && kFastStep >= second - first,
                  "one fast LFO frame crosses either short interval");
    if (step == kFastStep && fraction < second) return 0;
    const uint32_t end = step == kFastStep ? cell :
        (fraction < first ? first : (fraction < second ? second : cell));
    // A slightly short run repeats one lookup. A long run would cross a
    // cell boundary and change the sound. Round the reciprocal down.
    constexpr int shift = step == kSlowStep ? 25 : 28;
    constexpr uint32_t inverse = (1u << shift) / step;
    static_assert(inverse <= UINT32_MAX / mask, "phase product fits");
    return ((end - 1 - fraction) * inverse) >> shift;
  }

  float* buffer_;
  uint32_t pos_;
  
  float amount_;
  float depth_;
  
  uint32_t phase_1_;
  uint32_t phase_2_;
  
  DISALLOW_COPY_AND_ASSIGN(Ensemble);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_ENSEMBLE_H_