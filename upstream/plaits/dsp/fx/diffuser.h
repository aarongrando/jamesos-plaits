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
    typedef DataType<FORMAT_12_BIT> D12;
    // Delay line bases: each line starts after the previous one (+ 1).
    enum {
      kAp1Base = 0, kAp1Len = 126,
      kAp2Base = kAp1Base + kAp1Len + 1, kAp2Len = 180,
      kAp3Base = kAp2Base + kAp2Len + 1, kAp3Len = 269,
      kAp4Base = kAp3Base + kAp3Len + 1, kAp4Len = 444,
      kDapaBase = kAp4Base + kAp4Len + 1, kDapaLen = 1653,
      kDapbBase = kDapaBase + kDapaLen + 1, kDapbLen = 2010,
      kDelBase = kDapbBase + kDapbLen + 1, kDelLen = 3411
    };
    static_assert(kDelBase + kDelLen <= kSize, "diffuser memory full");
    const int32_t mask = kSize - 1;
    uint16_t* __restrict buf = buffer_;
    const float kap = 0.625f;
    const float klp = 0.75f;
    float lp = lp_decay_;
    int32_t wp = write_ptr_;
    float lfo_value = lfo_.value();
    while (size--) {
      --wp;
      if (wp < 0) {
        wp += kSize;
      }
      if ((wp & 31) == 0) {
        lfo_value = lfo_.Next();
      }
      float acc = 0.0f;
      float prev = 0.0f;
      float in = *in_out;
      acc += in;

      // ap1
      float r = D12::Decompress(buf[(wp + kAp1Base + kAp1Len - 1) & mask]);
      prev = r;
      acc += r * kap;
      buf[(wp + kAp1Base) & mask] = D12::Compress(acc);
      acc *= -kap;
      acc += prev;
      // ap2
      r = D12::Decompress(buf[(wp + kAp2Base + kAp2Len - 1) & mask]);
      prev = r;
      acc += r * kap;
      buf[(wp + kAp2Base) & mask] = D12::Compress(acc);
      acc *= -kap;
      acc += prev;
      // ap3
      r = D12::Decompress(buf[(wp + kAp3Base + kAp3Len - 1) & mask]);
      prev = r;
      acc += r * kap;
      buf[(wp + kAp3Base) & mask] = D12::Compress(acc);
      acc *= -kap;
      acc += prev;
      // ap4, modulated read
      {
        float offset = 400.0f;
        offset += 43.0f * lfo_value;
        MAKE_INTEGRAL_FRACTIONAL(offset);
        float a = D12::Decompress(buf[(wp + offset_integral + kAp4Base) & mask]);
        float b = D12::Decompress(
            buf[(wp + offset_integral + kAp4Base + 1) & mask]);
        float x = a + (b - a) * offset_fractional;
        prev = x;
        acc += x * kap;
      }
      buf[(wp + kAp4Base) & mask] = D12::Compress(acc);
      acc *= -kap;
      acc += prev;
      // del, modulated read
      {
        float offset = 3070.0f;
        offset += 340.0f * lfo_value;
        MAKE_INTEGRAL_FRACTIONAL(offset);
        float a = D12::Decompress(buf[(wp + offset_integral + kDelBase) & mask]);
        float b = D12::Decompress(
            buf[(wp + offset_integral + kDelBase + 1) & mask]);
        float x = a + (b - a) * offset_fractional;
        prev = x;
        acc += x * rt;
      }
      lp += klp * (acc - lp);
      acc = lp;
      // dapa
      r = D12::Decompress(buf[(wp + kDapaBase + kDapaLen - 1) & mask]);
      prev = r;
      acc += r * -kap;
      buf[(wp + kDapaBase) & mask] = D12::Compress(acc);
      acc *= kap;
      acc += prev;
      // dapb
      r = D12::Decompress(buf[(wp + kDapbBase + kDapbLen - 1) & mask]);
      prev = r;
      acc += r * kap;
      buf[(wp + kDapbBase) & mask] = D12::Compress(acc);
      acc *= -kap;
      acc += prev;
      // del write, wet
      buf[(wp + kDelBase) & mask] = D12::Compress(acc);
      acc *= 2.0f;
      const float wet = acc;
      *in_out += amount * (wet - *in_out);
      ++in_out;
    }
    lp_decay_ = lp;
    write_ptr_ = wp;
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
