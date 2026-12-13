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
  
  // The same arithmetic as the FxEngine program it replaces (reads, writes
  // and interpolation in the same order), with the write pointer, the LFO and
  // the low-pass state held in locals for the whole block: the float member
  // state would otherwise be reloaded every sample because the output buffer
  // may alias it.
  void Process(float amount, float rt, float* in_out, size_t size) {
    // Carry the first four allpasses in the delay memory's Q12 units.
    // Convert back before updating the feedback pole to retain its
    // rounding even for very small tails.
    struct RawTap {
      static inline float Decompress(uint16_t v) {
        return static_cast<float>(static_cast<int16_t>(v));
      }
      static inline float Interpolate(
          const uint16_t* buf, uint32_t index, float fraction,
          uint32_t tap_mask = kSize - 1) {
        const int32_t a = static_cast<int16_t>(buf[index & tap_mask]);
        const int32_t b = static_cast<int16_t>(buf[(index + 1) & tap_mask]);
        return static_cast<float>(a) + (b - a) * fraction;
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
    };
    // A fixed tap reads its oldest cell before the next delay writes
    // there. Share that address so each fixed tap needs just one index.
    // Keep both interpolated taps clear of the next delay line.
    enum {
      kAp1Base = 0, kAp1Len = 126,
      kAp2Base = kAp1Base + kAp1Len - 1, kAp2Len = 180,
      kAp3Base = kAp2Base + kAp2Len - 1, kAp3Len = 269,
      kAp4Base = kAp3Base + kAp3Len - 1, kAp4Len = 444,
      kDapaBase = kAp4Base + kAp4Len + 1, kDapaLen = 1653,
      kDapbBase = kDapaBase + kDapaLen - 1, kDapbLen = 2010,
      kDelBase = kDapbBase + kDapbLen - 1, kDelLen = 3411
    };
    static_assert(kDelBase + kDelLen <= kSize, "diffuser memory full");
    const int32_t mask = kSize - 1;
    uint16_t* __restrict buf = buffer_;
    const float kap = 0.625f;
    const float klp = 0.75f;
    float lp = lp_decay_;
    uint32_t wp = (write_ptr_ - 1u) & mask;
    float lfo_value = lfo_.value();
    while (size) {
      // Read indices count down. At each multiple of 32 the LFO changes
      // before the read. Both interpolators reuse that position until the
      // next multiple, including across a delay memory wrap.
      const int32_t remaining = wp & 31;
      if (!remaining) lfo_value = lfo_.Next();
      const float ap = 400.0f + 43.0f * lfo_value;
      const float del = 3070.0f + 340.0f * lfo_value;
      MAKE_INTEGRAL_FRACTIONAL(ap);
      MAKE_INTEGRAL_FRACTIONAL(del);
      size_t count = std::min(size, size_t(remaining ? remaining : 32));
      const uint32_t ap_base = kAp4Base + ap_integral;
      const uint32_t del_base = kDelBase + del_integral;
      size -= count;
      // A slice counts down to the next LFO update. When its input
      // allpasses stay contiguous, direct addressing avoids a wrap mask
      // on each tap. The wrap case keeps the full ring calculation.
      auto run = [&](uint32_t tap_mask) __attribute__((always_inline)) {
        do {
          float acc = 0.0f;
          float prev = 0.0f;
          float in = *in_out * 4096.0f;
          acc += in;

          // ap1
          float r = RawTap::Decompress(buf[(wp + kAp1Base + kAp1Len - 1) & tap_mask]);
          prev = r;
          acc += r * kap;
          buf[(wp + kAp1Base) & tap_mask] = RawTap::Compress(acc);
          acc *= -kap;
          acc += prev;
          // ap2
          r = RawTap::Decompress(buf[(wp + kAp2Base + kAp2Len - 1) & tap_mask]);
          prev = r;
          acc += r * kap;
          buf[(wp + kAp2Base) & tap_mask] = RawTap::Compress(acc);
          acc *= -kap;
          acc += prev;
          // ap3
          r = RawTap::Decompress(buf[(wp + kAp3Base + kAp3Len - 1) & tap_mask]);
          prev = r;
          acc += r * kap;
          buf[(wp + kAp3Base) & tap_mask] = RawTap::Compress(acc);
          acc *= -kap;
          acc += prev;
          // ap4, modulated read
          prev = RawTap::Interpolate(buf, wp + ap_base, ap_fractional, tap_mask);
          acc += prev * kap;
          buf[(wp + kAp4Base) & tap_mask] = RawTap::Compress(acc);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          {
#pragma clang fp reassociate(off)
            // Keep the R3 feedback sum in its original rounding order.
            // The delayed samples are signed 16-bit integers. Their difference
            // fits in binary32, so the common Q12 scale can follow interpolation.
            const float delta = (prev * (1.0f / 4096.0f) - lp)
                + acc * (-kap / 4096.0f);
            const float delayed = RawTap::Interpolate(
                buf, wp + del_base, del_fractional);
            // Particle sets rt in [0.25, 0.75], so this scale is exact.
            lp += klp * (delta + delayed * (rt * (1.0f / 4096.0f)));
          }
          // Work in the delay cells' Q12 units. Keep the R3 addition order.
          // The first two reads use the oldest cells of adjacent delays.
          float wet;
          {
#pragma clang fp reassociate(off)
            const float ra = RawTap::Decompress(buf[(wp + kDapbBase) & mask]);
            const float rb = RawTap::Decompress(buf[(wp + kDelBase) & mask]);
            const float dapa = lp * 4096.0f - ra * kap;
            buf[(wp + kDapaBase) & tap_mask] = RawTap::Compress(dapa);
            const float dapb = (rb * kap + ra) + dapa * kap;
            buf[(wp + kDapbBase) & mask] = RawTap::Compress(dapb);
            const float del = rb - dapb * kap;
            buf[(wp + kDelBase) & mask] = RawTap::Compress(del);
            wet = del * (2.0f / 4096.0f);
            // A nonzero tap is at least one unit. Only two zero taps
            // can carry a subnormal tail through the final products.
            // Recover their original scale before they could underflow.
            if (__builtin_expect(__builtin_fabsf(lp) < 1.0e-35f, 0)) {
              if (lp != 0.0f && ra == 0.0f && rb == 0.0f) {
                wet = ((lp * kap) * -kap) * 2.0f;
              }
            }
          }
#else
          typedef DataType<FORMAT_12_BIT> D12;
          acc *= 1.0f / 4096.0f;
          prev *= 1.0f / 4096.0f;
          acc *= -kap;
          acc += prev;
          // del, modulated read
          {
            float a = D12::Decompress(buf[(wp + del_base) & mask]);
            float b = D12::Decompress(
                buf[(wp + del_base + 1) & mask]);
            float x = a + (b - a) * del_fractional;
            prev = x;
            acc += x * rt;
          }
          lp += klp * (acc - lp);
          acc = lp;
          // dapa
          r = D12::Decompress(buf[(wp + kDapaBase + kDapaLen - 1) & mask]);
          prev = r;
          acc += r * -kap;
          buf[(wp + kDapaBase) & mask] = RawTap::Compress(acc * 4096.0f);
          acc *= kap;
          acc += prev;
          // dapb
          r = D12::Decompress(buf[(wp + kDapbBase + kDapbLen - 1) & mask]);
          prev = r;
          acc += r * kap;
          buf[(wp + kDapbBase) & mask] = RawTap::Compress(acc * 4096.0f);
          acc *= -kap;
          acc += prev;
          // del write, wet
          buf[(wp + kDelBase) & mask] = RawTap::Compress(acc * 4096.0f);
          acc *= 2.0f;
          const float wet = acc;
#endif
          *in_out += amount * (wet - *in_out);
          ++in_out;
          wp = (wp - 1) & mask;
        } while (--count);
      };
      // At a nonzero write position the slice length never exceeds wp.
      // Extend direct addressing through the first feedback write.
      // The remaining feedback taps keep the wrap mask.
      if (wp != 0 && wp + kDapaBase <= mask && ap_base + 1 <= kDapaBase) {
        run(~0u);
      } else {
        run(mask);
      }
    }
    lp_decay_ = lp;
    write_ptr_ = (wp + 1) & mask;
  }
  
 private:
  enum { kSize = 8192 };
  uint16_t* buffer_;
  int32_t write_ptr_;
  stmlib::CosineOscillator lfo_;
  float lp_decay_;
  
  DISALLOW_COPY_AND_ASSIGN(Diffuser);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_DIFFUSER_H_
