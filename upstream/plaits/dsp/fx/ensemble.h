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
  
  // Both signals enter the delay divided by this gain. The two gains of the
  // mix put it back, which spares the writer two products per frame.
  static constexpr float kInputGain = 0.33f;

  // The two channels of the delay lie one after the other.
  static constexpr size_t kChannel = 512;

  // The writer reads left and right, and writes both channels of the delay.
  template<class Writer>
  __attribute__((always_inline)) inline void ProcessWithInput(
      float* left, float* right, size_t size, bool with_aux, Writer writer) {
    while (size) {
      const size_t n = std::min(size, size_t(kMaxRun));
      writer(left, right, buffer_ + pos_, n);
      ProcessBlock(left, right, n, with_aux);
      left += n;
      right += n;
      size -= n;
    }
  }

 private:
  void ProcessBlock(float* __restrict left, float* __restrict right,
                    size_t size, bool with_aux) {
    // Both channels share each tap address, with the third tap reading the
    // opposite channel. Depth stays in [0, 1], so delays span 16..368 frames
    // plus one for the blend.
    float* __restrict buffer = buffer_;
    uint32_t pos = pos_;
    // A run of frames past the period stays contiguous until the end of the
    // block. Copy it to the start of the ring for the next ones. Conversely,
    // the first frames of the ring are repeated after its end, for the taps
    // that cross it.
    const size_t end = pos + size;
    pos_ = end >= kPeriod ? end - kPeriod : end;
    if (__builtin_expect(end > kPeriod, 0)) {
      Copy(buffer + kPeriod, buffer, end - kPeriod);
    } else if (__builtin_expect(pos < kMaxCell, 0)) {
      Copy(buffer + pos, buffer + kPeriod + pos,
           std::min(end, size_t(kMaxCell)) - pos);
    }

    const float wet = amount_ * (0.33f * kInputGain);
    const float dry = (1.0f - amount_ * 0.5f) * kInputGain;
    const float slow_depth = depth_ * 160.0f;
    const float fast_depth = depth_ * 16.0f;
    // Keep the dry input index in range even at the start of the ring.
    uint32_t origin = pos;
    const uint32_t first = origin;
    const ptrdiff_t kOther = kChannel;
    uint32_t slow = phase_1_;
    uint32_t fast = phase_2_;
    phase_1_ = slow + size * kSlowStep;
    phase_2_ = fast + size * kFastStep;
    // With a dry mix the taps have no effect. The delay and the two unsigned
    // LFO phases have moved on for re-entry.
    if (__builtin_expect(amount_ == 0.0f, 0)) {
      const float* in = buffer + pos;
      for (; size; --size) {
        *right++ = in[kChannel] * kInputGain;
        *left++ = *in++ * kInputGain;
      }
      return;
    }
    const auto cell = [](uint32_t phase) __attribute__((always_inline)) {
      uint32_t index = phase >> (32 - kSineLUTBits);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Keep the cell index for the scaled R3 word loads.
      __asm__("" : "+r"(index));
#endif
      return lut_sine[index];
    };
    while (size) {
      // A slow LFO cell spans several fast cell changes. Read its
      // three taps once, then split this interval at the fast edges.
      slow += kSlowStep;
      size_t slow_run = std::min(size, static_cast<size_t>(
          1 + FramesBeforeCellChange<kSlowStep>(slow)));
      size -= slow_run;
      const float slow_0 = cell(slow) * slow_depth + 192.0f;
      const float slow_120 = cell(slow + kOneThird) * slow_depth + 192.0f;
      const float slow_240 = cell(slow + kTwoThirds) * slow_depth + 192.0f;
      slow += (slow_run - 1) * kSlowStep;
      while (slow_run) {
        fast += kFastStep;
        const float mod_1 = cell(fast) * fast_depth + slow_0;
        const float mod_2 = cell(fast + kOneThird) * fast_depth + slow_120;
        const float mod_3 = cell(fast + kTwoThirds) * fast_depth + slow_240;

        // Each lookup reads a single table cell. Hold the three offsets for
        // exactly as long as all six select their current cells.
        const size_t run = std::min(slow_run, static_cast<size_t>(
            1 + FramesBeforeCellChange<kFastStep>(fast)));
        slow_run -= run;
        fast += (run - 1) * kFastStep;
        MAKE_INTEGRAL_FRACTIONAL(mod_1);
        MAKE_INTEGRAL_FRACTIONAL(mod_2);
        MAKE_INTEGRAL_FRACTIONAL(mod_3);
        const auto tap = [=](int delay) __attribute__((always_inline)) {
          // Start at the older of the two samples used in interpolation.
          // A negative position is large, and the wrapped one is not.
          const uint32_t base = origin - 1u - delay;
          return buffer + std::min<uint32_t>(base, base + kPeriod);
        };
        const float* a = tap(mod_1_integral);
        const float* b = tap(mod_2_integral);
        const float* c = tap(mod_3_integral) + kChannel;
        const float* in = buffer + origin;
        float* out = left + (origin - first);
        for (bool last = !with_aux; ; last = true) {
          MixRun(a, b, c, in, out, run, mod_1_fractional,
                 mod_2_fractional, mod_3_fractional, wet, dry);
          if (last) break;
          // The same frames of the other channel. MixRun leaves its pointers
          // past the frames it read.
          ptrdiff_t back = static_cast<ptrdiff_t>(run);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          // Leave these offsets here, where one output does not need them.
          __asm__("" : "+r"(back));
#endif
          a += kOther - 2 - back;
          b += kOther - 2 - back;
          c -= kOther + 1 + back;
          in += kOther - back;
          out = right + (origin - first);
        }
        origin += run;
      }
    }
  }

  // Each tap reads x + (previous x - x) * fraction. The three products of a
  // frame also serve the next one, so hold their sum instead of taking the
  // differences. This takes 12 operations per frame.
  static __attribute__((always_inline)) inline void MixRun(
      const float*& a, const float*& b, const float*& c, const float*& input,
      float*& out, size_t size, float fraction_a, float fraction_b,
      float fraction_c, float wet, float dry) {
    float held = *a++ * fraction_a + *b++ * fraction_b + *c++ * fraction_c;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // One frame needs all sixteen registers. The compiler spills some, and
    // leaves most loads out of the arithmetic packets. Here each of the five
    // memory accesses shares one: a packet reads its operands before either
    // half writes. x and y enter with the frame's first two taps and leave
    // with those of the next frame, which stay inside the delay. All operands
    // are tied outputs or are read only. Only out is written.
#define PLAITS_ENSEMBLE_FRAME(next, held, store) \
        next " = %0 * %10 (f)" store \
        "%2 = %0 + %1 (f) #\n" \
        "%0 = [%5++=4]\n" \
        "%1 = %1 * %11 (f)\n" \
        "%2 = %2 + %0 (f)\n" \
        next " = " next " + %1 (f) #\n" \
        "%1 = [%6++=4]\n" \
        "%0 = %0 * %12 (f)\n" \
        "%1 = %1 * %14 (f)\n" \
        next " = " next " + %0 (f) #\n" \
        "%0 = [%3++=4]\n" \
        held " = " held " - " next " (f)\n" \
        "%2 = %2 + " held " (f)\n" \
        "%2 = %2 * %13 (f)\n" \
        "%2 = %2 + %1 (f) #\n" \
        "%1 = [%4++=4]\n"
#define PLAITS_ENSEMBLE_OPERANDS \
        : "+&w"(x), "+&w"(y), "=&w"(sum), "+&w"(a), "+&w"(b), "+&w"(c), \
          "+&w"(input), "+&w"(out), "+&r"(held), "=&r"(next) \
        : "r"(fraction_a), "r"(fraction_b), "r"(fraction_c), "r"(wet), \
          "r"(dry) \
        : "cc", "memory"
    float x = *a++;
    float y = *b++;
    float sum, next;
    if (size & 1) {
      __asm__ volatile(
          PLAITS_ENSEMBLE_FRAME("%9", "%8", "\n")
          "[%7++=4] = %2\n"
          PLAITS_ENSEMBLE_OPERANDS);
      held = next;
    }
    size >>= 1;
    // One copy of the loop serves both parities.
    __asm__("" : "+r"(size));
    for (; size; --size) {
      __asm__ volatile(
          PLAITS_ENSEMBLE_FRAME("%9", "%8", "\n")
          PLAITS_ENSEMBLE_FRAME("%8", "%9", " #\n[%7++=4] = %2\n")
          "[%7++=4] = %2\n"
          PLAITS_ENSEMBLE_OPERANDS);
    }
#undef PLAITS_ENSEMBLE_OPERANDS
#undef PLAITS_ENSEMBLE_FRAME
#else
    do {
      const float x = *a++;
      const float y = *b++;
      const float z = *c++;
      const float next = x * fraction_a + y * fraction_b + z * fraction_c;
      *out++ = ((x + y + z) + (held - next)) * wet + *input++ * dry;
      held = next;
    } while (--size);
    ++a;
    ++b;
#endif
  }

  static inline void Copy(const float* from, float* to, size_t size) {
    for (; size; --size) {
      to[kChannel] = from[kChannel];
      *to++ = *from++;
    }
  }

 public:
  inline void set_amount(float amount) {
    amount_ = amount;
  }
  
  inline void set_depth(float depth) {
    depth_ = depth;
  }
  
 private:
  // The writer fills up to kMaxRun frames past the ring before the taps read
  // it. The oldest one read is 369 frames behind the first of them.
  static constexpr size_t kPeriod = 446;
  static constexpr size_t kMaxRun = 66;
  static_assert(kPeriod + kMaxRun <= kChannel && kPeriod >= kMaxRun + 369,
                "a block fits and keeps the frames of its taps");
  // The most frames, rounded up, that one cell of the fast LFO spans.
  static constexpr size_t kMaxCell = 16;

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