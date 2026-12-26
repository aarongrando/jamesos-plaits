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

// Hide a value from the optimizer. This emits no instruction.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#define FM1_DIFFUSER_KEEP(x) __asm__("" : "+r"(x))
#else
#define FM1_DIFFUSER_KEEP(x)
#endif

namespace plaits {

class Diffuser {
 public:
  Diffuser() { }
  ~Diffuser() { }
  
  void Init(uint16_t* buffer) {
    buffer_ = buffer;
    write_ptr_ = 0;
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
  }
  
  void Reset() {
    std::fill(&buffer_[0], &buffer_[kSize], 0);
    write_ptr_ = 0;
  }
  
  // Keep the first four allpasses in the delay memory's Q12 units.
  // Keep each multiply and addition in order. Rounding a sample to a
  // different delay cell value can feed back for thousands of frames.
  void Process(float amount, float rt, float* in_out, size_t size) {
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
    const uint32_t mask = kSize - 1;
    const float kap = 0.625f;
    const float klp = 0.75f;
    float lp = lp_decay_;
    uint32_t wp = (write_ptr_ - 1u) & mask;
    float lfo_value = lfo_.value();
    while (size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Read the pointer again for each slice, so that it does not hold a
      // register that the frame loop needs.
      __asm__("" : : : "memory");
#endif
      uint16_t* const buf = buffer_;
      // Read indices count down. At each multiple of 32 the LFO changes
      // before the read. Both interpolators reuse that position until the
      // next multiple, including across a delay memory wrap.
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
      const uint32_t dapb = (wp + kDapbBase) & mask;
      const uint32_t feedback = (wp + kDelBase) & mask;
      const uint32_t tap_base = kDelBase + del_integral;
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
#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
      del_far *= 1.0f / 4096.0f;
#endif
      const bool contiguous = wp + kDapaBase <= mask && ap_base < kDapaBase;
      const int32_t dapb_offset = dapb - wp;
      const int32_t feedback_offset = feedback - wp;
      const int32_t tap_offset = tap - wp;
      uint16_t* p = &buf[wp + 1];
      uint32_t i = wp + 1;
      wp = (wp - count) & mask;
      auto run = [&](bool direct) __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
        auto near = [&](uint32_t offset) __attribute__((always_inline))
            -> uint16_t& {
          return direct ? p[offset] : buf[(i + offset) & mask];
        };
        auto far = [&](int32_t offset, uint32_t base)
            __attribute__((always_inline)) -> uint16_t& {
          return direct ? p[offset] : buf[(i + base) & mask];
        };
        do {
          // Address every tap from one pointer or index. The compiler would
          // otherwise keep one base per tap, reloaded from the stack.
          if (direct) {
            --p;
            FM1_DIFFUSER_KEEP(p);
          } else {
            --i;
            FM1_DIFFUSER_KEEP(i);
          }
          const float in = *in_out;
          // ap1, ap2, ap3
          float r = Decompress(near(kAp2Base));
          float w = in * 4096.0f + r * kap;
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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          const float del_near = Decompress(far(tap_offset, tap_base));
          const float delayed = del_near + (del_far - del_near) * del_fractional;
          lp += klp * (((next - lp) - w * kap) + delayed * rt);
          del_far = del_near;
          // dapa, dapb, del write
          const float ra = Decompress(far(dapb_offset, kDapbBase));
          const float rb = Decompress(far(feedback_offset, kDelBase));
          w = lp - ra * kap;
          near(kDapaBase) = Compress(w);
          w = (rb * kap + ra) + w * kap;
          far(dapb_offset, kDapbBase) = Compress(w);
          w = rb - w * kap;
          far(feedback_offset, kDelBase) = Compress(w);
          // Reload the input to save one live register across the frame.
          FM1_DIFFUSER_KEEP(in_out);
          const float dry = *in_out;
          *in_out++ = dry + amount * (w * (2.0f / 4096.0f) - dry);
#else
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
#endif
        } while (--count);
      };
      // The near taps only need a wrap mask in one slice out of eight.
      if (contiguous) {
        run(true);
      } else {
        run(false);
      }
    }
    lp_decay_ = lp;
    write_ptr_ = (wp + 1) & mask;
  }

 private:
  enum { kSize = 8192 };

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
  int32_t write_ptr_;
  stmlib::CosineOscillator lfo_;
  float lp_decay_;  // Q12 on R3, normalized on the host.
  
  DISALLOW_COPY_AND_ASSIGN(Diffuser);
};

}  // namespace plaits

#undef FM1_DIFFUSER_KEEP

#endif  // PLAITS_DSP_FX_DIFFUSER_H_
