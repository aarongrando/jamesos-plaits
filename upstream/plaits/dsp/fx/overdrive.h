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
// Distortion/overdrive.

#ifndef PLAITS_DSP_FX_OVERDRIVE_H_
#define PLAITS_DSP_FX_OVERDRIVE_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"

namespace plaits {
  
class Overdrive {
 public:
  Overdrive() { }
  ~Overdrive() { }
  
  void Init() {
    pre_gain_ = 0.0f;
    post_gain_ = 0.0f;
  }
  
  // Keep the half-drive offset with the transfer function. R3 folds it
  // into the squashing curve before the drive value is rounded.
  __attribute__((noinline)) void ProcessKick(
      float amount, float* in_out, size_t size) {
    Process(0.5f + 0.5f * amount, in_out, size);
  }

  __attribute__((always_inline)) inline void Process(
      float drive, float* in_out, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // At minimum drive both targets are constants. A rounded step
    // which leaves each gain unchanged repeats for the entire block.
    if (drive == 0.5f && size) {
#pragma clang fp reassociate(off)
      const float nominal = 1.0f / stmlib::SoftClip(
          0.33f + 0.75f * (0.375f - 0.33f));
      const float pre = pre_gain_;
      const float post = post_gain_;
      const float n = static_cast<float>(size);
      if (pre + (0.375f - pre) / n == pre &&
          post + (nominal - post) / n == post) {
        // With both gains fixed, adjacent clips are independent.
        // Expose four at a time to the R3 scheduler.
        const auto apply = [&](size_t frames) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
          while (frames--) {
            const float x = pre * *in_out;
            // Keep the two denominator multiplies in SoftLimit order.
            // The rounded square is above 9 for exactly the values beyond 3.
            const float square = x * x;
            const float sample = __builtin_expect(square > 9.0f, 0)
                ? __builtin_copysignf(1.0f, x)
                : (x * (27.0f + square)) / (27.0f + 9.0f * x * x);
            *in_out++ = sample * post;
          }
        };
        if (size % 4 == 0) {
          do {
            apply(4);
            size -= 4;
          } while (size);
        } else {
          apply(size);
        }
        return;
      }
    }
#endif
    const float drive_2 = drive * drive;
    const float pre_gain_a = drive * 0.5f;
    const float pre_gain_b = drive_2 * drive_2 * drive * 24.0f;
    const float pre_gain = pre_gain_a + (pre_gain_b - pre_gain_a) * drive_2;
    const float drive_squashed = drive * (2.0f - drive);
    const float post_gain = 1.0f / stmlib::SoftClip(
          0.33f + drive_squashed * (pre_gain - 0.33f));
    
    stmlib::ParameterInterpolator pre_gain_modulation(
        &pre_gain_,
        pre_gain,
        size);
    
    stmlib::ParameterInterpolator post_gain_modulation(
        &post_gain_,
        post_gain,
        size);
    
    while (size--) {
      float pre = pre_gain_modulation.Next() * *in_out;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      const float sample = __builtin_expect(__builtin_fabsf(pre) > 3.0f, 0)
          ? __builtin_copysignf(1.0f, pre)
          : stmlib::SoftLimit(pre);
#else
      const float sample = stmlib::SoftClip(pre);
#endif
      *in_out++ = sample * post_gain_modulation.Next();
    }
  }
  
  // The gains glide from their values at the end of the previous block.
  struct SavedState {
    float pre_gain;
    float post_gain;
  };

  void SaveState(SavedState* dest) const {
    dest->pre_gain = pre_gain_;
    dest->post_gain = post_gain_;
  }

  void RestoreState(const SavedState& src) {
    pre_gain_ = src.pre_gain;
    post_gain_ = src.post_gain;
  }

 private:
  float pre_gain_;
  float post_gain_;
  
  DISALLOW_COPY_AND_ASSIGN(Overdrive);
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_OVERDRIVE_H_
