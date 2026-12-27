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
// Granular diffuser.

#ifndef PLAITS_DSP_FX_DIFFUSER_H_
#define PLAITS_DSP_FX_DIFFUSER_H_

#include "stmlib/stmlib.h"

#include "plaits/dsp/fx/fx_engine.h"

namespace plaits {

class Diffuser {
 public:
  Diffuser() { }
  ~Diffuser() { }
  
  void Init(uint16_t* buffer) {
    buffer_ = buffer;
#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
    write_ptr_ = 0;
#endif
#if PLAITS_INTERNAL_SAMPLE_RATE == 44100
    // Official: SetLFOFrequency(LFO_1, 0.3f / 48000.0f), a fixed per-sample
    // increment that FxEngine multiplies by 32. Keep it unchanged at the
    // 44.1 kHz reference rate.
    lfo_.Init<stmlib::COSINE_OSCILLATOR_APPROXIMATE>(
        (0.3f / 48000.0f) * 32.0f);
#else
    lfo_.Init<stmlib::COSINE_OSCILLATOR_APPROXIMATE>(
        (0.3f / kSampleRate) * 32.0f);
#endif
    lp_decay_ = 0.0f;
    set_mix(0.0f, 0.0f);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    slice_.to_q12 = 4096.0f;
    slice_.klp = 0.75f;
    slice_.from_q12 = 2.0f / 4096.0f;
    Rewind();
#endif
  }

  void set_mix(float amount, float rt) {
    slice_.amount = amount;
    slice_.rt = rt;
  }
  
  void Reset() {
    std::fill(&buffer_[0], &buffer_[kSize], 0);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    Rewind();
#else
    write_ptr_ = 0;
#endif
  }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The delay memory runs backwards here, because only a load or store which
  // then advances its address can share a packet with arithmetic. It wraps
  // before its end, so that a cell can be read ahead.
  __attribute__((noinline)) void Rewind() {
    static const uint16_t base[kFixed] = {
        0, kAp4Base, kDapaBase, kDapbBase, kDelBase, kAp2Base, kAp3Base };
    for (int i = 0; i < kFixed; ++i) {
      slice_.fixed[i] = buffer_ + (kRing - base[i]) % kRing;
    }
    until_wrap_ = 0;
    until_tick_ = 31;  // The LFO moves before every 32nd frame.
    left_ = 0;
    Modulate(lfo_.value());
  }

  // Place the interpolated taps. Also fetch the last cells they passed.
  inline __attribute__((always_inline)) void Modulate(float lfo_value) {
    const float ap = 400.0f + 43.0f * lfo_value;
    const float del = 3070.0f + 340.0f * lfo_value;
    MAKE_INTEGRAL_FRACTIONAL(ap);
    MAKE_INTEGRAL_FRACTIONAL(del);
    slice_.ap_frac = ap_fractional;
    slice_.del_frac = del_fractional;
    uint16_t* const start = buffer_;
    const auto place = [&](uint16_t* p, int32_t offset, float* passed)
        __attribute__((always_inline)) {
      p -= offset;
      if (p < start) p += kRing;
      *passed = Decompress(p == start ? p[kRing - 1] : p[-1]);
      return p;
    };
    slice_.ap = place(slice_.fixed[1], ap_integral, &ap_passed_);
    slice_.del = place(slice_.fixed[4], del_integral, &del_passed_);
  }

  // Find how many frames remain until a cursor wraps or the LFO moves.
  inline __attribute__((always_inline)) void Seek() {
    uint16_t* const start = buffer_;
    uint16_t* const end = start + kRing;
    if (__builtin_expect(!until_wrap_, 0)) {
      int32_t least = kRing;
#pragma clang loop unroll(disable)
      for (int i = 0; i < kFixed; ++i) {
        if (slice_.fixed[i] == end) slice_.fixed[i] = start;
        least = std::min<int32_t>(least, end - slice_.fixed[i]);
      }
      until_wrap_ = least;
    }
    if (!until_tick_) {
      until_tick_ = 32;
      Modulate(lfo_.Next());
    }
    if (slice_.ap == end) slice_.ap = start;
    if (slice_.del == end) slice_.del = start;
    int32_t count = std::min<int32_t>(until_tick_, until_wrap_);
    count = std::min<int32_t>(count, end - slice_.ap);
    count = std::min<int32_t>(count, end - slice_.del);
    until_tick_ -= count;
    until_wrap_ -= count;
    left_ = count;
  }

  // Keep the allpasses and the loop filter in the delay memory's Q12 units.
  // Keep each multiply and addition in order. Rounding a sample to a
  // different delay cell value can feed back for thousands of frames.
  inline __attribute__((always_inline)) void Process(
      float* in_out, size_t size) {
    do {
      if (!left_) Seek();
      const uint32_t count = std::min<uint32_t>(left_, size);
      left_ -= count;
      size -= count;
      register Slice* data __asm__("r0") = &slice_;
      register float* io __asm__("r1") = in_out;
      register uint16_t* ap2 __asm__("r2") = slice_.fixed[5];
      register uint16_t* ap3 __asm__("r3") = slice_.fixed[6];
      register float low __asm__("r10") = lp_decay_;
      // r11 and r12 carry the previous near cells of the interpolators.
      register float af __asm__("r11") = ap_passed_;
      register float df __asm__("r12") = del_passed_;
      register float coeff __asm__("r13") = 0.625f;
      register uint32_t n __asm__("r14") = count;
      // r10 holds the low-pass state, r13 the allpass gain, and r5 the cell
      // that ap2 reads next. Each # pairs two independent operations. In
      // order, a frame feeds
      //   w = 4096 * in + ap2 * k            to ap1
      //   w = (ap2 - w * k) + ap3 * k        to ap2, and likewise to ap3
      //   w = (ap4 - w * k) + near + (far - near) * frac, times k, to ap4,
      // then the low-pass, DAPA, DAPB and the feedback store. Only stored
      // copies are truncated and saturated. The near cells of a frame are
      // the far cells of the next one, so frames alternate their registers.
#define FM1_DIFFUSER_FRAME(AF, AN, DF, DN) \
        "r15 = sextra(r5, p:0, l:16) #\n" \
        "r4 = [r1+0]\n" \
        "r15 = itof(r15) #\n" \
        "r6 = [r0+52]\n" \
        AN " = r15 * r13 (f) #\n" \
        "r7 = [r0+0]\n" \
        DN " = r4 * r6 (f) #\n" \
        "r4 = h[r3+0] (u)\n" \
        AN " = " DN " + " AN " (f) #\n" \
        "r6 = [r0+28]\n" \
        "r5 = ftoi(" AN ") (trunc)\n" \
        DN " = sextra(r4, p:0, l:16) #\n" \
        "r4 = h[r6++=2] (u)\n" \
        "r6 = sat16(r5) (s) #\n" \
        "[r0+28] = r6\n" \
        AN " = " AN " * r13 (f) #\n" \
        "r5 = [r0+4]\n" \
        DN " = itof(" DN ") #\n" \
        "h[r7++=2] = r6\n" \
        "r15 = r15 - " AN " (f) #\n" \
        "[r0+0] = r7\n" \
        AN " = " DN " * r13 (f) #\n" \
        "r6 = h[r5+0] (u)\n" \
        "r15 = r15 + " AN " (f)\n" \
        AN " = sextra(r6, p:0, l:16) #\n" \
        "r6 = [r0+36]\n" \
        "r7 = ftoi(r15) (trunc)\n" \
        "r15 = r15 * r13 (f)\n" \
        "r7 = sat16(r7) (s)\n" \
        "r4 = r4.l (s)\n" \
        "r7 = " DN " - r15 (f) #\n" \
        "h[r2++=2] = r7\n" \
        "r15 = itof(" AN ")\n" \
        AN " = itof(r4)\n" \
        DN " = r15 * r13 (f) #\n" \
        "r4 = [r0+32]\n" \
        AF " = " AF " - " AN " (f)\n" \
        DN " = r7 + " DN " (f) #\n" \
        "r7 = h[r4++=2] (u)\n" \
        "r4 = ftoi(" DN ") (trunc) #\n" \
        "[r0+32] = r4\n" \
        AF " = " AF " * r6 (f)\n" \
        "r6 = sat16(r4) (s) #\n" \
        "r4 = [r0+40]\n" \
        DN " = " DN " * r13 (f) #\n" \
        "h[r3++=2] = r6\n" \
        "r6 = r7.l (s)\n" \
        "r7 = r15 - " DN " (f)\n" \
        DN " = itof(r6)\n" \
        AF " = " AN " + " AF " (f) #\n" \
        "r6 = [r0+12]\n" \
        "r15 = " AF " * r13 (f)\n" \
        DF " = " DF " - " DN " (f)\n" \
        "r15 = r7 + r15 (f)\n" \
        DF " = " DF " * r4 (f)\n" \
        "r7 = ftoi(r15) (trunc) #\n" \
        "r4 = h[r6+0] (u)\n" \
        "r7 = sat16(r7) (s)\n" \
        DF " = " DN " + " DF " (f)\n" \
        "r7 = r15 * r13 (f) #\n" \
        "h[r5++=2] = r7\n" \
        "r15 = sextra(r4, p:0, l:16) #\n" \
        "r4 = [r0+44]\n" \
        "r7 = " AF " - r7 (f) #\n" \
        "[r0+4] = r5\n" \
        AF " = " DF " * r4 (f) #\n" \
        "r4 = [r0+16]\n" \
        AF " = r7 + " AF " (f) #\n" \
        "r7 = [r0+56]\n" \
        AF " = " AF " - r10 (f)\n" \
        DF " = itof(r15) #\n" \
        "r5 = h[r4+0] (u)\n" \
        AF " = " AF " * r7 (f)\n" \
        "r7 = " DF " * r13 (f)\n" \
        "r10 = r10 + " AF " (f)\n" \
        "r5 = r5.l (s)\n" \
        "r7 = r10 - r7 (f)\n" \
        AF " = itof(r5)\n" \
        "r15 = r7 * r13 (f)\n" \
        "r5 = " AF " * r13 (f)\n" \
        DF " = " DF " + r15 (f)\n" \
        "r7 = ftoi(r7) (trunc)\n" \
        DF " = " DF " + r5 (f) #\n" \
        "r5 = [r0+8]\n" \
        "r7 = sat16(r7) (s)\n" \
        "r7 = ftoi(" DF ") (trunc) #\n" \
        "h[r5++=2] = r7\n" \
        DF " = " DF " * r13 (f) #\n" \
        "[r0+8] = r5\n" \
        "r5 = sat16(r7) (s) #\n" \
        "r7 = [r0+60]\n" \
        AF " = " AF " - " DF " (f) #\n" \
        "h[r6++=2] = r5\n" \
        DF " = ftoi(" AF ") (trunc) #\n" \
        "[r0+12] = r6\n" \
        AF " = " AF " * r7 (f) #\n" \
        "r6 = [r1+0]\n" \
        "r5 = sat16(" DF ") (s) #\n" \
        "r7 = [r0+48]\n" \
        "r5 = " AF " - r6 (f) #\n" \
        "h[r4++=2] = r5\n" \
        "r4 = r5 * r7 (f) #\n" \
        "[r0+16] = r4\n" \
        "r4 = r6 + r4 (f) #\n" \
        "r5 = h[r2+0] (u)\n" \
        "[r1++=4] = r4\n"
      // A slice enters the loop at its remainder. Both register orders
      // start with the same cells.
      __asm__ volatile(
          "r4 = r14 & 3 #\n"
          "r5 = h[r2+0] (u)\n"
          "r14 = r14 + 3\n"
          "r14 = r14 >> 2\n"
          "r8 = r11\n"
          "r9 = r12\n"
          "if (r4 == 1) goto .Lone%=\n"
          "if (r4 == 2) goto .Ltwo%=\n"
          "if (r4 == 3) goto .Lthree%=\n"
          ".Ldiff%=:\n"
          FM1_DIFFUSER_FRAME("r11", "r8", "r12", "r9")
          ".Lthree%=:\n"
          FM1_DIFFUSER_FRAME("r8", "r11", "r9", "r12")
          ".Ltwo%=:\n"
          FM1_DIFFUSER_FRAME("r11", "r8", "r12", "r9")
          ".Lone%=:\n"
          FM1_DIFFUSER_FRAME("r8", "r11", "r9", "r12")
          "if (--r14 != 0) goto .Ldiff%=\n"
          : "+r"(io), "+r"(ap2), "+r"(ap3), "+r"(low),
            "+r"(af), "+r"(df), "+r"(n)
          : "r"(data), "r"(coeff)
          : "r4", "r5", "r6", "r7", "r8", "r9", "r15", "memory", "cc");
#undef FM1_DIFFUSER_FRAME
      in_out = io;
      slice_.fixed[5] = ap2;
      slice_.fixed[6] = ap3;
      lp_decay_ = low;
      ap_passed_ = af;
      del_passed_ = df;
    } while (size);
  }
#else
  // Keep the first four allpasses in the delay memory's Q12 units.
  // Keep each multiply and addition in order. Rounding a sample to a
  // different delay cell value can feed back for thousands of frames.
  void Process(float* in_out, size_t size) {
    const float amount = slice_.amount;
    const float rt = slice_.rt;
    const uint32_t mask = kSize - 1;
    const float kap = 0.625f;
    const float klp = 0.75f;
    const float to_q12 = 4096.0f;
    float lp = lp_decay_;
    uint32_t wp = (write_ptr_ - 1u) & mask;
    while (size) {
      uint16_t* const buf = buffer_;
      // Read indices count down. At each multiple of 32 the LFO changes
      // before the read. Both interpolators reuse that position until the
      // next multiple, including across a delay memory wrap.
      float lfo_value = lfo_.value();
      uint32_t count = wp & 31;
      if (!count) {
        lfo_value = lfo_.Next();
        count = 32;
      }
      const float ap = 400.0f + 43.0f * lfo_value;
      const float del = 3070.0f + 340.0f * lfo_value;
      MAKE_INTEGRAL_FRACTIONAL(ap);
      MAKE_INTEGRAL_FRACTIONAL(del);
      const uint32_t ap_base = kAp4Base + ap_integral;
      const uint32_t tap_base = kDelBase + del_integral;
      const uint32_t dapb = (wp + kDapbBase) & mask;
      const uint32_t feedback = (wp + kDelBase) & mask;
      const uint32_t tap = (wp + tap_base) & mask;
      // End the slice where the write position or a far tap wraps, so that
      // one pointer reaches them all at fixed offsets inside the memory.
      count = std::min<uint32_t>(count, size);
      count = std::min(count, wp + 1);
      count = std::min(count, dapb + 1);
      count = std::min(count, feedback + 1);
      count = std::min(count, tap + 1);
      size -= count;
      // The farther cell of a frame is the nearer cell of the one before.
      float ap_far = Decompress(buf[(wp + ap_base + 1) & mask]);
      float del_far = Decompress(buf[(tap + 1) & mask]);
      del_far *= 1.0f / 4096.0f;
      const bool contiguous = wp + kDapaBase <= mask && ap_base < kDapaBase;
      const int32_t dapb_offset = dapb - wp;
      const int32_t feedback_offset = feedback - wp;
      const int32_t tap_offset = tap - wp;
      uint16_t* p = &buf[wp + 1];
      uint32_t i = wp + 1;
      wp = (wp - count) & mask;
      auto run = [&](bool direct)
          __attribute__((always_inline)) {
        auto near = [&](uint32_t offset) __attribute__((always_inline))
            -> uint16_t& {
          return direct ? p[offset] : buf[(i + offset) & mask];
        };
        auto far = [&](int32_t offset, uint32_t base)
            __attribute__((always_inline)) -> uint16_t& {
          return direct ? p[offset] : buf[(i + base) & mask];
        };
        const auto frame = [&]() __attribute__((always_inline)) {
          // Address every tap from one pointer or index. The compiler would
          // otherwise keep one base per tap, reloaded from the stack.
          if (direct) {
            --p;
          } else {
            --i;
          }
          const float in = *in_out;
          // ap1, ap2, ap3
          float r = Decompress(near(kAp2Base));
          float w = in * to_q12 + r * kap;
          float next = Decompress(near(kAp3Base));  // Distinct cells.
          near(0) = Compress(w);
          w = (r - w * kap) + next * kap;
          near(kAp2Base) = Compress(w);
          r = Decompress(near(kAp4Base));
          w = (next - w * kap) + r * kap;
          const float ap_near = Decompress(near(ap_base));
          near(kAp3Base) = Compress(w);
          // ap4, modulated read
          next = ap_near + (ap_far - ap_near) * ap_fractional;
          ap_far = ap_near;
          w = (r - w * kap) + next * kap;
          near(kAp4Base) = Compress(w);
          // del, modulated read, and the low-pass
          // Preserve the reference host's normalized feedback path.
          typedef DataType<FORMAT_12_BIT> D12;
          float wet = next * (1.0f / 4096.0f) - w * (kap / 4096.0f);
          const float del_near = D12::Decompress(far(tap_offset, tap_base));
          wet += (del_near + (del_far - del_near) * del_fractional) * rt;
          del_far = del_near;
          lp += klp * (wet - lp);

          const float ra = D12::Decompress(far(dapb_offset, kDapbBase));
          wet = lp - ra * kap;
          near(kDapaBase) = Compress(wet * 4096.0f);
          wet = wet * kap + ra;
          const float rb = D12::Decompress(far(feedback_offset, kDelBase));
          wet += rb * kap;
          far(dapb_offset, kDapbBase) = Compress(wet * 4096.0f);
          wet = rb - wet * kap;
          far(feedback_offset, kDelBase) = Compress(wet * 4096.0f);
          *in_out++ = in + amount * (wet * 2.0f - in);
        };
        do frame(); while (--count);
      };
      if (contiguous) {
        run(true);
      } else {
        run(false);
      }
    }
    lp_decay_ = lp;
    write_ptr_ = (wp + 1) & mask;
  }
#endif

 private:
  enum { kSize = 8192 };

  // A fixed tap reads its oldest cell before the next delay writes
  // there. Share that address so each fixed tap needs just one index.
  // Keep both interpolated taps clear of the next delay line.
  enum {
    kAp1Len = 126,
    kAp2Base = kAp1Len - 1, kAp2Len = 180,
    kAp3Base = kAp2Base + kAp2Len - 1, kAp3Len = 269,
    kAp4Base = kAp3Base + kAp3Len - 1, kAp4Len = 444,
    kDapaBase = kAp4Base + kAp4Len + 1, kDapaLen = 1653,
    kDapbBase = kDapaBase + kDapaLen - 1, kDapbLen = 2010,
    kDelBase = kDapbBase + kDapbLen - 1, kDelLen = 3411
  };
  static_assert(kDelBase + kDelLen <= kSize, "diffuser memory full");

  static inline float Decompress(uint16_t v) {
    return static_cast<float>(static_cast<int16_t>(v));
  }

  static inline uint16_t Compress(float v) {
    const int32_t sample = static_cast<int32_t>(v);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    int32_t clipped;
    __asm__("%0 = sat16(%1) (s)" : "=r"(clipped) : "r"(sample) : "cc");
    return static_cast<uint16_t>(clipped);
#else
    return static_cast<uint16_t>(
        std::min<int32_t>(32767, std::max<int32_t>(-32768, sample)));
#endif
  }

  uint16_t* buffer_;
  stmlib::CosineOscillator lfo_;
  float lp_decay_;  // Q12 on R3, normalized on the host.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The cursors rest on the next cell. All but the interpolated taps read the
  // oldest cell of a delay before the next one writes there.
  enum { kFixed = 7, kRing = kSize - 32 };
  static_assert(kDelBase + kDelLen <= kRing && kRing % 32 == 0,
                "diffuser ring");
  uint16_t left_;  // Frames until a cursor or the LFO needs attention.
  uint16_t until_wrap_, until_tick_;  // From the end of these frames.
  float ap_passed_, del_passed_;

  // One low register addresses the cursors, gains and constants that don't
  // fit in registers. The assembly uses these byte offsets.
  struct Slice {
    uint16_t* fixed[kFixed];  // ap1, ap4, dapa, dapb, feedback, ap2, ap3
    uint16_t *ap, *del;
    float ap_frac, del_frac, rt, amount, to_q12, klp, from_q12;
  } slice_;
  static_assert(__builtin_offsetof(Slice, ap) == 28 &&
                __builtin_offsetof(Slice, from_q12) == 60,
                "R3 diffuser slice layout");
#else
  uint16_t write_ptr_;
  struct {
    float amount, rt;
  } slice_;
#endif

  DISALLOW_COPY_AND_ASSIGN(Diffuser);
};

}  // namespace plaits


#endif  // PLAITS_DSP_FX_DIFFUSER_H_
