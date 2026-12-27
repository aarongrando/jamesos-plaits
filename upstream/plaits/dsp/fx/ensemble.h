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

#include <stddef.h>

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
  
  // The delay needs kSize words, and the taps live beside it.
  struct Taps;

  void Init(float* buffer, Taps* taps) {
    pos_ = 0;
    clock_ = 0;
    buffer_ = buffer;
    taps_ = taps;
  }
  
  // Another model may have used the delay and the taps. Fill in both, except
  // for what Set computes before the next block. The LFOs keep their phases.
  void Reset() {
    std::fill(buffer_, buffer_ + kSize, 0.0f);
    pos_ = 0;
    taps_->table = lut_sine;
    taps_->centre = 192.0f;
    taps_->buffer = buffer_;
    taps_->fast_step = kFastStep;
    taps_->slow_step = kSlowStep;
  }
  
  // The two channels of the delay lie one after the other.
  static constexpr size_t kChannel = 652;
  static constexpr size_t kSize = 2 * kChannel;

  // The writer reads left and right, and writes both channels of the delay.
  template<class Writer>
  __attribute__((always_inline)) inline void ProcessWithInput(
      float* left, float* right, size_t size, Writer writer) {
    while (size) {
      // Stop at the end of the ring.
      const size_t n = std::min(size, std::min(size_t(kMaxRun), kPeriod - pos_));
      writer(left, right, buffer_ + pos_, n);
      ProcessBlock(left, right, n);
      left += n;
      right += n;
      size -= n;
    }
  }

 private:
  __attribute__((noinline)) void ProcessBlock(float* __restrict left, float* __restrict right,
                    size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    // Both channels share each tap address, with the third tap reading the
    // opposite channel. Depth stays in [0, 1], so delays span 16..368 frames
    // plus one for the blend.
    float* __restrict buffer = buffer_;
    const uint32_t pos = pos_;
    // Repeat the first frames of the ring after its end, for the taps that
    // cross it.
    const size_t end = pos + size;
    pos_ = end == kPeriod ? 0 : end;
    if (__builtin_expect(pos < kMaxCell, 0)) {
      Copy(buffer + pos, buffer + kPeriod + pos,
           std::min(end, size_t(kMaxCell)) - pos);
    }
    const float* in = buffer + pos;
    clock_ += size;
    // With a dry mix the taps have no effect. The delay and the clock have
    // moved on, and the taps catch up when the mix changes.
    if (__builtin_expect(amount_ == 0.0f, 0)) {
      for (; size; --size) {
        *right++ = in[kChannel];
        *left++ = *in++;
      }
      return;
    }

    // Sum the taps in the output buffers one after the other. Each tap then
    // changes its delay only at its own two LFO cell edges.
    AddTaps(pos - 1u, left, right, size);
    MixRun(in, left, right, size, amount_, dry_);
  }

  // Where one tap stands. It rests while neither of its LFOs changes cell,
  // and keeps its delay from one block to the next.
  struct Tap {
    uint32_t remaining;       // Frames left with this delay.
    uint32_t delay;           // Whole frames, in bytes.
    float fraction;
    uint32_t slow_remaining;  // Frames left in the slow cell after these.
    uint32_t fast_phase;      // Both phases are those of the next cell.
    float offset;
    uint32_t slow_phase;
  };

 public:
  // The three taps, with the settings of both LFOs beside the first one.
  struct Taps {
    Tap first;
    const float* table;
    float fast_depth;
    float centre;
    float slow_depth;
    uint32_t spare[2];
    float* buffer;
    uint32_t fast_step;
    uint32_t slow_step;
    Tap second;
    uint32_t unused[9];
    Tap third;
    Tap& get(int i) { return i == 0 ? first : i == 1 ? second : third; }
  };

 private:
  // Store the first interpolated tap in both outputs and add the others. The
  // third one reads the opposite channel. Start at the older of the two
  // samples used in interpolation.
  __attribute__((always_inline)) inline void AddTaps(
      uint32_t previous, float* __restrict l, float* __restrict r,
      size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // A slow LFO cell spans several fast ones, and the delay rests while
    // neither changes. All sixteen registers are live. The setup is the
    // scalar code below. No cell lasts more than fifteen frames, so each run
    // jumps to its length in one straight piece. Each sample serves as the
    // next frame's older one in the same register, so odd and even frames
    // swap registers. Loads and stores share packets with unrelated
    // arithmetic. The first channel reads one sample ahead, which
    // stays inside the delay.
    // The address of a tap is ready several instructions before its first
    // load, which would wait for it otherwise.
    previous *= sizeof(float);
    const float* a;
    const float* b;
    uint32_t run;
    float x, next_x, y, next_y, sum, fraction;
    Taps* tap = taps_;
#define PLAITS_TAP_FIRST(x, nx, y, ny) \
        "%4 = %4 * %6 (f) #\n" ny " = [%7++=4]\n" \
        "%4 = " nx " + %4 (f)\n" \
        x " = %4 * %14 (f)\n" \
        "%4 = " y " - " ny " (f) #\n[%9++=4] = " x "\n" \
        "%4 = %4 * %6 (f) #\n" x " = [%8++=4]\n" \
        "%4 = " ny " + %4 (f)\n" \
        y " = %4 * %14 (f)\n" \
        "%4 = " nx " - " x " (f) #\n[%10++=4] = " y "\n"
#define PLAITS_TAP_NEXT(x, nx, y, ny) \
        "%4 = %4 * %6 (f) #\n" x " = [%9+0]\n" \
        "%4 = " nx " + %4 (f) #\n" ny " = [%7++=4]\n" \
        "%4 = %4 * %14 (f)\n" \
        x " = " x " + %4 (f)\n" \
        "%4 = " y " - " ny " (f) #\n[%9++=4] = " x "\n" \
        "%4 = %4 * %6 (f) #\n" y " = [%10+0]\n" \
        "%4 = " ny " + %4 (f) #\n" x " = [%8++=4]\n" \
        "%4 = %4 * %14 (f)\n" \
        y " = " y " + %4 (f)\n" \
        "%4 = " nx " - " x " (f) #\n[%10++=4] = " y "\n"
#define PLAITS_TAP_EVEN(FRAME) FRAME("%0", "%1", "%2", "%3")
#define PLAITS_TAP_ODD(FRAME) FRAME("%1", "%0", "%3", "%2")
// Go on with the cell a tap stands in, or start with a new one.
#define PLAITS_TAP_START(name) \
        "%5 = %1 #\n%2 = [%7+4]\n" \
        "if (%1 == 0) goto .L" name "_more%=\n" \
        "%4 = %12 - %2 #\n%3 = [%8+52]\n" \
        "%0 = %4 + %17 #\n%1 = [%7+8]\n" \
        "%0 = umin(%0, %4)\n" \
        "%8 = %3 + %0\n" \
        "%6 = %1\n" \
        "goto .L" name "_run%=\n"
// The next fast cell and its frames. A cell that outlasts the block leaves the
// size below zero.
#define PLAITS_TAP_RUN(FRAME, name, TABLE) \
        ".L" name "_more%=:\n" \
        "%0 = [%7+16]\n" \
        ".L" name "_fast%=:\n" \
        "%5 = %0 ^ -1 #\n%2 = [%7+12]\n" \
        "%3 = %0 >> 23 #\n%1 = [%8+28]\n" \
        "if (%2 == 0) goto .Ltap_slow%=\n" \
        "%5 = uextra(%5, p:0, l:23)\n" \
        "%5 = %5 * %16\n" \
        "%3 = [%1+%3<<2]\n" \
        "%5 = %5 >> 28 #\n%1 = [%8+32]\n" \
        "%3 = %3 * %1 (f) #\n%1 = [%7+20]\n" \
        "%5 = %5 + 1\n" \
        "%3 = %3 + %1 (f) #\n%1 = [%8+36]\n" \
        "%5 = umin(%5, %2)\n" \
        "%3 = %3 + %1 (f) #\n%1 = [%8+56]\n" \
        "%2 = %2 - %5\n" \
        "%1 = %1 * %5\n" \
        "%0 = %0 + %1 #\n[%7+12] = %2\n" \
        "%2 = ftoi(%3) (trunc) #\n[%7+16] = %0\n" \
        "%1 = ftof(%3) (trunc)\n" \
        "%2 = %2 << 2\n" \
        "%1 = %3 - %1 (f) #\n[%7+4] = %2\n" \
        "%4 = %12 - %2 #\n%3 = [%8+52]\n" \
        "%0 = %4 + %17\n" \
        "%0 = umin(%0, %4)\n" \
        "%8 = %3 + %0\n" \
        "%6 = %1 #\n[%7+8] = %1\n" \
        /* Up to %5 frames of the left channel from %8 on. */ \
        ".L" name "_run%=:\n" \
        "%7 = %8 + %19\n" \
        "%1 = umin(%5, %13)\n" \
        "%13 = %13 - %5\n" \
        "%5 = %1 << 2\n" \
        "%12 = %12 + %5 #\n%0 = [%8++=4]\n" \
        "%5 = %5 >> 1 #\n%1 = [%8++=4]\n" \
        "%4 = %0 - %1 (f) #\n%3 = [%7+0]\n" \
        "%0 = %1 #\n%2 = [%7++=4]\n" \
        "tbh [%5] ;\n" \
        ".Ljts" #TABLE "%=:\n" \
        ".short (.L" name "15_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "1_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "2_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "3_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "4_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "5_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "6_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "7_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "8_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "9_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "10_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "11_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "12_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "13_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "14_%=-.Ljts" #TABLE "%=)/2\n" \
        ".short (.L" name "15_%=-.Ljts" #TABLE "%=)/2\n" \
        ".p2align 1, 0x0\n" \
        ".L" name "15_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "14_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "13_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "12_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "11_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "10_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "9_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "8_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "7_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "6_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "5_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "4_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "3_%=:\n" PLAITS_TAP_ODD(FRAME) \
        ".L" name "2_%=:\n" PLAITS_TAP_EVEN(FRAME) \
        ".L" name "1_%=:\n" PLAITS_TAP_ODD(FRAME) \
        "%7 = %11\n" \
        "%8 = %15\n" \
        "ifs (%13 > 0) goto .L" name "_more%=\n"
    __asm__ volatile(
        "%7 = %11\n"
        "%8 = %15\n"
        "[--sp] = {%13}\n"
        "%1 = [%7+0]\n"
        PLAITS_TAP_START("first")
        PLAITS_TAP_RUN(PLAITS_TAP_FIRST, "first", 9021)
        "%1 = 0 - %13\n"
        ".Ltap_next%=:\n"
        "%11 = %11 + 64 #\n[%7+0] = %1\n"
        "%7 = %11 #\n%2 = [sp+0]\n"
        "%13 = %2\n"
        "%2 = %2 << 2\n"
        "%9 = %9 - %2\n"
        "%10 = %10 - %2\n"
        "%12 = %12 - %2 #\n%1 = [%7+0]\n"
        PLAITS_TAP_START("next")
        PLAITS_TAP_RUN(PLAITS_TAP_NEXT, "next", 9022)
        // The third tap reads the opposite channel.
        "%0 = %11 - %15\n"
        "%1 = 0 - %13\n"
        "%2 = %9\n"
        "%9 = %10\n"
        "%10 = %2\n"
        "if (%0 != 128) goto .Ltap_next%=\n"
        "[%7+0] = %1\n"
        "goto .Ltap_done%=\n"
        // The slow cell around it.
        ".Ltap_slow%=:\n"
        "%3 = [%7+24]\n"
        "%5 = %3 ^ -1 #\n%1 = [%8+28]\n"
        "%2 = %3 >> 23\n"
        "%5 = uextra(%5, p:0, l:23)\n"
        "%2 = [%1+%2<<2]\n"
        "%5 = %5 * %18 #\n%1 = [%8+40]\n"
        "%2 = %2 * %1 (f) #\n%1 = [%8+60]\n"
        "%5 = %5 >> 25\n"
        "%5 = %5 + 1\n"
        "%1 = %1 * %5\n"
        "%3 = %3 + %1 #\n[%7+20] = %2\n"
        "%2 = %5 #\n[%7+24] = %3\n"
        "[%7+12] = %2\n"
        "if (%11 == %15) goto .Lfirst_fast%=\n"
        "goto .Lnext_fast%=\n"
        ".Ltap_done%=:\n"
        "{%0} = [sp++]\n"
        : "=&w"(x), "=&w"(next_x), "=&w"(y), "=&w"(next_y),
          "=&r"(sum), "=&r"(run), "=&r"(fraction), "=&w"(a), "=&w"(b),
          "+&w"(l), "+&w"(r), "+&r"(tap), "+&r"(previous), "+&r"(size)
        : "r"(0.33f), "r"(taps_),
          "i"((1u << 28) / kFastStep), "i"(kPeriod * sizeof(float)),
          "i"((1u << 25) / kSlowStep), "i"(kChannel * sizeof(float))
        : "cc", "memory");
#undef PLAITS_TAP_RUN
#undef PLAITS_TAP_START
#undef PLAITS_TAP_ODD
#undef PLAITS_TAP_EVEN
#undef PLAITS_TAP_NEXT
#undef PLAITS_TAP_FIRST
    static_assert(1 + ((((1u << 23) - 1) * ((1u << 28) / kFastStep)) >> 28) ==
                  15, "the longest fast cell");
    static_assert(kSineLUTBits == 9 && sizeof(Tap) == 28 &&
                  offsetof(Taps, second) == 64 && offsetof(Taps, third) == 128,
                  "R3 tap layout");
#else
    for (int i = 0; i < 3; ++i) {
      Tap& tap = taps_->get(i);
      uint32_t at = previous;
      float* to = i == 2 ? r : l;
      float* to_other = i == 2 ? l : r;
      size_t remaining = size;
      while (remaining) {
        if (!tap.remaining) {
          if (!tap.slow_remaining) {
            tap.slow_remaining = FramesInCell<kSlowStep, 25>(tap.slow_phase);
            tap.offset = Cell(tap.slow_phase) * taps_->slow_depth;
            tap.slow_phase += tap.slow_remaining * kSlowStep;
          }
          const float delay = Cell(tap.fast_phase) * taps_->fast_depth +
              tap.offset + taps_->centre;
          tap.remaining = std::min<uint32_t>(
              tap.slow_remaining, FramesInCell<kFastStep, 28>(tap.fast_phase));
          tap.slow_remaining -= tap.remaining;
          tap.fast_phase += tap.remaining * kFastStep;
          MAKE_INTEGRAL_FRACTIONAL(delay);
          tap.delay = delay_integral * sizeof(float);
          tap.fraction = delay_fractional;
        }
        size_t run = std::min<size_t>(remaining, tap.remaining);
        tap.remaining -= run;
        remaining -= run;
        const float fraction = tap.fraction;
        // A negative position is large, and the wrapped one is not.
        const uint32_t base = at - tap.delay / sizeof(float);
        const float* a = buffer_ + std::min<uint32_t>(base, base + kPeriod);
        at += run;
        for (; run; --run) {
          const float* b = a + kChannel;
          const float x = (a[1] + (a[0] - a[1]) * fraction) * 0.33f;
          const float y = (b[1] + (b[0] - b[1]) * fraction) * 0.33f;
          *to = i ? *to + x : x;
          *to_other = i ? *to_other + y : y;
          ++a;
          ++to;
          ++to_other;
        }
      }
    }
#endif
  }

  static __attribute__((always_inline)) inline void MixRun(
      const float* in, float* __restrict left, float* __restrict right,
      size_t size, float wet, float dry) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    const float* in_other = in + kChannel;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // The right channel trails the left one by half a frame. The first frame
    // comes before the loop, which then starts where the rest fits. There is
    // always at least one.
    float x, y, z, w;
    float* const left_end = left + size;
    const uint32_t entry = (size - 1) % 12 * 2;
#define PLAITS_MIX_HEAD \
        "%0 = %0 * %9 (f)"
#define PLAITS_MIX_TAIL \
        "%1 = %1 * %10 (f) #\n%2 = [%7+0]\n" \
        "%0 = %0 + %1 (f) #\n%3 = [%5++=4]\n" \
        "%2 = %2 * %9 (f) #\n[%6++=4] = %0\n"
#define PLAITS_MIX_FRAME \
        "%3 = %3 * %10 (f) #\n%0 = [%6+0]\n" \
        "%2 = %2 + %3 (f) #\n%1 = [%4++=4]\n" \
        PLAITS_MIX_HEAD " #\n[%7++=4] = %2\n" PLAITS_MIX_TAIL
    __asm__ volatile(
        "%0 = [%6+0]\n"
        "%1 = [%4++=4]\n"
        PLAITS_MIX_HEAD "\n" PLAITS_MIX_TAIL
        "tbh [%11] ;\n"
        ".Ljts9023%=:\n"
        ".short (.Lmix_0_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_1_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_2_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_3_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_4_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_5_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_6_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_7_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_8_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_9_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_10_%=-.Ljts9023%=)/2\n"
        ".short (.Lmix_11_%=-.Ljts9023%=)/2\n"
        ".p2align 1, 0x0\n"
        ".Lmix_frame%=:\n"
        PLAITS_MIX_FRAME
        ".Lmix_11_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_10_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_9_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_8_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_7_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_6_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_5_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_4_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_3_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_2_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_1_%=:\n" PLAITS_MIX_FRAME
        ".Lmix_0_%=:\n"
        "if (%6 != %8) goto .Lmix_frame%=\n"
        "%3 = %3 * %10 (f)\n"
        "%2 = %2 + %3 (f)\n"
        "[%7++=4] = %2\n"
        : "=&w"(x), "=&w"(y), "=&w"(z), "=&w"(w), "+&w"(in),
          "+&w"(in_other), "+&w"(left), "+&w"(right)
        : "r"(left_end), "r"(wet), "r"(dry), "r"(entry)
        : "cc", "memory");
#undef PLAITS_MIX_FRAME
#undef PLAITS_MIX_TAIL
#undef PLAITS_MIX_HEAD
#else
    for (; size; --size) {
      *left = *left * wet + *in++ * dry;
      *right = *right * wet + *in_other++ * dry;
      ++left;
      ++right;
    }
#endif
  }

  static inline void Copy(const float* from, float* to, size_t size) {
    for (; size; --size) {
      to[kChannel] = from[kChannel];
      *to++ = *from++;
    }
  }

 public:
  // Start new cells from the clock, as the delays depend on the depth.
  void Set(float amount, float depth) {
    amount_ = amount;
    dry_ = 1.0f - amount * 0.5f;
    taps_->slow_depth = depth * 160.0f;
    taps_->fast_depth = depth * 16.0f;
    const uint32_t frames = clock_ + 1;
    for (int i = 0; i < 3; ++i) {
      Tap& tap = taps_->get(i);
      // Two thirds round up to one step more than twice a third.
      const uint32_t phase = i * kOneThird + (i >> 1);
      tap.remaining = tap.slow_remaining = 0;
      tap.fast_phase = phase + frames * kFastStep;
      tap.slow_phase = phase + frames * kSlowStep;
    }
  }
  
 private:
  // The writer fills up to kMaxRun frames before the taps read the ring. The
  // oldest one read is 369 frames behind the first of them. Whole runs end
  // with the ring when they are multiples of twelve.
  static constexpr size_t kPeriod = 636;
  static constexpr size_t kMaxRun = 264;
  // The most frames, rounded up, that one cell of the fast LFO spans.
  static constexpr size_t kMaxCell = 16;
  static_assert(kPeriod + kMaxCell <= kChannel && kPeriod >= kMaxRun + 369,
                "a run keeps the frames of its taps");

  static constexpr uint32_t kOneThird = 1417339207u;
  static constexpr uint32_t kSlowStep = 67289u;
  static constexpr uint32_t kFastStep = 589980u;

  static inline float Cell(uint32_t phase) {
    uint32_t index = phase >> (32 - kSineLUTBits);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep the cell index for the scaled R3 word loads.
    __asm__("" : "+r"(index));
#endif
    return lut_sine[index];
  }

  // The frames from this phase on that read the same table cell.
  template<uint32_t step, int shift>
  static inline size_t FramesInCell(uint32_t phase) {
    constexpr uint32_t mask = (1u << (32 - kSineLUTBits)) - 1;
    // A slightly short run repeats one lookup. A long run would cross a
    // cell boundary and change the sound. Round the reciprocal down.
    constexpr uint32_t inverse = (1u << shift) / step;
    static_assert(inverse <= UINT32_MAX / mask, "phase product fits");
    return 1 + (((~phase & mask) * inverse) >> shift);
  }

  uint32_t pos_;
  
  float amount_;
  float dry_;
  // All frames so far, which give the phases of both LFOs.
  uint32_t clock_;
  float* buffer_;
  Taps* taps_;
  
  DISALLOW_COPY_AND_ASSIGN(Ensemble);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_ENSEMBLE_H_