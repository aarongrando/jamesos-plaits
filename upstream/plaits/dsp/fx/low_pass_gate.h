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
// Approximative low pass gate.

#ifndef PLAITS_DSP_FX_LOW_PASS_GATE_H_
#define PLAITS_DSP_FX_LOW_PASS_GATE_H_

#include <algorithm>

#include "plaits_config.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/parameter_interpolator.h"

namespace plaits {
  
class LowPassGate {
 public:
  LowPassGate() { }
  ~LowPassGate() { }
  
  void Init() {
    previous_gain_ = 0.0f;
    filter_.Init();
  }

  void ResetFilterState() {
    filter_.Reset();
  }

  bool PrepareFilter(float frequency) {
    return filter_.set_f_q_if_changed<stmlib::FREQUENCY_DIRTY>(frequency, 0.4f);
  }

  void CopyPreparedFilterFrom(const LowPassGate& source) {
    filter_.CopyCoefficientsAndCacheFrom(source.filter_);
  }
  
  void Process(
      float gain,
      float frequency,
      float hf_bleed,
      float* in_out,
      size_t size,
      bool filter_prepared = false) {
    stmlib::ParameterInterpolator gain_modulation;
#if FM1_PLAITS_FAST_LPG_INVERSE_SIZE
    if (size == 12u) {
      gain_modulation.InitWithStep(&previous_gain_, gain, 1.0f / 12.0f);
    } else if (size == 24u) {
      gain_modulation.InitWithStep(&previous_gain_, gain, 1.0f / 24.0f);
    } else {
      gain_modulation.Init(&previous_gain_, gain, size);
    }
#else
    gain_modulation.Init(&previous_gain_, gain, size);
#endif
    if (!filter_prepared) filter_.set_f_q<stmlib::FREQUENCY_DIRTY>(frequency, 0.4f);
    while (size--) {
      const float s = *in_out * gain_modulation.Next();
      const float lp = filter_.Process<stmlib::FILTER_MODE_LOW_PASS>(s);
      *in_out++ = lp + (s - lp) * hf_bleed;
    }
  }
  
  void Process(
      float gain,
      float frequency,
      float hf_bleed,
      float* in,
      short* out,
      size_t size,
      size_t stride,
      bool filter_prepared = false) {
#if FM1_PLAITS_FAST_LPG_INVERSE_SIZE && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    float current = previous_gain_;
    float add = gain - current;
    if (size == 12u) add *= 1.0f / 12.0f;
    else if (size == 24u) add *= 1.0f / 24.0f;
    else add /= static_cast<float>(size);
    if (!filter_prepared) filter_.set_f_q<stmlib::FREQUENCY_DIRTY>(frequency, 0.4f);
    stmlib::Svf::Gate gate(filter_);
    // Keep each gain increment separately rounded after unrolling.
    // The R3 multiply-accumulate rounds the product before adding it.
    auto next = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      current += add;
      const float s = *in++ * current;
      const float lp = gate.Next(s);
      float mixed = lp;
      __asm__("%0 += %1 * %2 (f)" : "+r"(mixed) : "r"(s - lp), "r"(hf_bleed));
      return stmlib::Clip16(1 + static_cast<int32_t>(mixed));
    };
    // Interleaved voice outputs use 12 or 24 frames.
    if (stride == 2 && (size & 3) == 0) {
#pragma clang loop unroll_count(4)
      while (size--) {
        *out = next();
        out += 2;
      }
    } else {
      while (size--) {
        *out = next();
        out += stride;
      }
    }
    gate.Save(filter_);
    previous_gain_ = current;
#else
    stmlib::ParameterInterpolator gain_modulation;
#if FM1_PLAITS_FAST_LPG_INVERSE_SIZE
    if (size == 12u) {
      gain_modulation.InitWithStep(&previous_gain_, gain, 1.0f / 12.0f);
    } else if (size == 24u) {
      gain_modulation.InitWithStep(&previous_gain_, gain, 1.0f / 24.0f);
    } else {
      gain_modulation.Init(&previous_gain_, gain, size);
    }
#else
    gain_modulation.Init(&previous_gain_, gain, size);
#endif
    if (!filter_prepared) filter_.set_f_q<stmlib::FREQUENCY_DIRTY>(frequency, 0.4f);
    while (size--) {
      const float s = *in++ * gain_modulation.Next();
      const float lp = filter_.Process<stmlib::FILTER_MODE_LOW_PASS>(s);
      *out = stmlib::Clip16(1 + static_cast<int32_t>(lp + (s - lp) * hf_bleed));
      out += stride;
    }
#endif
  }
  
 private:
  float previous_gain_;
  stmlib::Svf filter_;
  
  DISALLOW_COPY_AND_ASSIGN(LowPassGate);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_LOW_PASS_GATE_H_
