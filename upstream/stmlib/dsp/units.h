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
// Conversion from semitones to frequency ratio.

#ifndef STMLIB_DSP_UNITS_H_
#define STMLIB_DSP_UNITS_H_

#include "stmlib/stmlib.h"
#include "stmlib/dsp/dsp.h"

namespace stmlib {

#if FM1_PLAITS_EXPAND_PITCH_AND_SHAPE
extern float lut_pitch_ratio_high[257];
void InitPitchRatios();
#else
extern const float lut_pitch_ratio_high[257];
#endif
extern const float lut_pitch_ratio_low[257];

#if defined(FM1_PLAITS_VCF_RENDER_RAM) && \
    FM1_PLAITS_VCF_RENDER_RAM && defined(FM1_PLAITS_VCF_TU)
#define STMLIB_VCF_UNITS_INLINE __attribute__((always_inline)) inline
#else
#define STMLIB_VCF_UNITS_INLINE inline
#endif

STMLIB_VCF_UNITS_INLINE float SemitonesToRatio(float semitones) {
  float pitch = semitones + 128.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The table selects whole semitones and 1/256-semitone steps.
  // Scaling the nonnegative pitch by a power of two before truncation
  // leaves both indices unchanged. Keep the multiply after rounding
  // pitch so the compiler cannot rescale the caller's additions.
  int32_t position;
  {
#pragma clang fp reassociate(off)
    position = static_cast<int32_t>(pitch * 256.0f);
  }
  return lut_pitch_ratio_high[position >> 8] *
      lut_pitch_ratio_low[position & 255];
#else
  MAKE_INTEGRAL_FRACTIONAL(pitch)

  return lut_pitch_ratio_high[pitch_integral] * \
      lut_pitch_ratio_low[static_cast<int32_t>(pitch_fractional * 256.0f)];
#endif
}

#undef STMLIB_VCF_UNITS_INLINE

inline float SemitonesToRatioSafe(float semitones) {
  float scale = 1.0f;
  while (semitones > 120.0f) {
    semitones -= 120.0f;
    scale *= 1024.0f;
  }
  while (semitones < -120.0f) {
    semitones += 120.0f;
    scale *= 1.0f / 1024.0f;
  }
  return scale * SemitonesToRatio(semitones);
}


inline float Exp2Safe(float value) {
  return SemitonesToRatioSafe(value * 12.0f);
}

}  // namespace stmlib

#endif  // STMLIB_DSP_UNITS_H_
