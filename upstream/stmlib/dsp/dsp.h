// Copyright 2012 Emilie Gillet.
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
// DSP utility routines.

#ifndef STMLIB_UTILS_DSP_DSP_H_
#define STMLIB_UTILS_DSP_DSP_H_

#include "stmlib/stmlib.h"

#include <cmath>
#include <math.h>

namespace stmlib {

#define MAKE_INTEGRAL_FRACTIONAL(x) \
  int32_t x ## _integral = static_cast<int32_t>(x); \
  float x ## _fractional = x - static_cast<float>(x ## _integral);

#if defined(FM1_HARMONIC_RAM_TU)
__attribute__((always_inline))
#endif
inline float Interpolate(const float* table, float index, float size) {
  index *= size;
  MAKE_INTEGRAL_FRACTIONAL(index)
  float a = table[index_integral];
  float b = table[index_integral + 1];
  return a + (b - a) * index_fractional;
}


inline float InterpolateHermite(const float* table, float index, float size) {
  index *= size;
  MAKE_INTEGRAL_FRACTIONAL(index)
  const float xm1 = table[index_integral - 1];
  const float x0 = table[index_integral + 0];
  const float x1 = table[index_integral + 1];
  const float x2 = table[index_integral + 2];
  const float c = (x1 - xm1) * 0.5f;
  const float v = x0 - x1;
  const float w = c + v;
  const float a = w + v + (x2 - x0) * 0.5f;
  const float b_neg = w + a;
  const float f = index_fractional;
  return (((a * f) - b_neg) * f + c) * f + x0;
}

#if defined(FM1_HARMONIC_RAM_TU)
__attribute__((always_inline))
#endif
inline float InterpolateWrap(const float* table, float index, float size) {
  index -= static_cast<float>(static_cast<int32_t>(index));
  index *= size;
  MAKE_INTEGRAL_FRACTIONAL(index)
  float a = table[index_integral];
  float b = table[index_integral + 1];
  return a + (b - a) * index_fractional;
}

inline float SmoothStep(float value) {
  return value * value * (3.0f - 2.0f * value);
}

#define ONE_POLE(out, in, coefficient) out += (coefficient) * ((in) - out);
#define SLOPE(out, in, positive, negative) { \
  float error = (in) - out; \
  out += (error > 0 ? positive : negative) * error; \
}
#define SLEW(out, in, delta) { \
  float error = (in) - out; \
  float d = (delta); \
  if (error > d) { \
    error = d; \
  } else if (error < -d) { \
    error = -d; \
  } \
  out += error; \
}

inline float Crossfade(float a, float b, float fade) {
  return a + (b - a) * fade;
}

#if defined(FM1_PLAITS_VCF_RENDER_RAM) && \
    FM1_PLAITS_VCF_RENDER_RAM && defined(FM1_PLAITS_VCF_TU)
#define STMLIB_VCF_DSP_INLINE __attribute__((always_inline)) inline
#else
#define STMLIB_VCF_DSP_INLINE inline
#endif

STMLIB_VCF_DSP_INLINE float SoftLimit(float x) {
  return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

STMLIB_VCF_DSP_INLINE float SoftClip(float x) {
  if (x < -3.0f) {
    return -1.0f;
  } else if (x > 3.0f) {
    return 1.0f;
  } else {
    return SoftLimit(x);
  }
}

#undef STMLIB_VCF_DSP_INLINE

#ifdef TEST
  inline int32_t Clip16(int32_t x) {
    if (x < -32768) {
      return -32768;
    } else if (x > 32767) {
      return 32767;
    } else {
      return x;
    }
  }
  inline uint16_t ClipU16(int32_t x) {
    if (x < 0) {
      return 0;
    } else if (x > 65535) {
      return 65535;
    } else {
      return x;
    }
  }
#else
  inline int32_t Clip16(int32_t x) {
    int32_t result;
    __asm ("ssat %0, %1, %2" : "=r" (result) :  "I" (16), "r" (x) );
    return result;
  }
  inline uint32_t ClipU16(int32_t x) {
    uint32_t result;
    __asm ("usat %0, %1, %2" : "=r" (result) :  "I" (16), "r" (x) );
    return result;
  }
#endif
  
#ifdef TEST
// The R3 has binary32 division but no square-root instruction. Refine
// a root estimate in its original scale, then round by integer residual.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
__attribute__((always_inline))
#endif
inline float SqrtInline(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off) contract(off)
  static_assert(sizeof(float) == sizeof(uint32_t), "binary32 required");
  uint32_t u;
  __builtin_memcpy(&u, &x, 4);
  if (u - 0x00800000u >= 0x7f000000u) return sqrtf(x);
  // Halve the exponent and fraction bits and add half the exponent bias.
  // The relative error is at most 6.1%. All intermediates remain normal,
  // including for the smallest and largest normal inputs.
  const uint32_t seed = (u >> 1) + 0x1fc00000u;
  float y;
  __builtin_memcpy(&y, &seed, 4);
  for (int i = 0; i < 3; ++i) {
    // The sum and its half are positive normals. Subtract one
    // exponent unit to halve it exactly on the R3 integer path.
    const float sum = y + x / y;
    uint32_t bits;
    __builtin_memcpy(&bits, &sum, 4);
    bits -= 0x00800000u;
    __builtin_memcpy(&y, &bits, 4);
  }
  uint32_t v;
  __builtin_memcpy(&v, &y, 4);
  // Scale x into [2^46, 2^48) by a power of four. Only its low word n
  // is needed. Subtract the seed exponent less one from the result bits
  // to keep the root's leading bit even across a rounding carry.
  const uint32_t n = u << (24 - ((u >> 23) & 1));
  const uint32_t offset = ((u >> 1) + 0x1f400000u) & 0x7f800000u;
  // Three Heron steps leave r within a few units of the root, so n - r^2
  // fits in a signed word. The exact midpoint test -r < d <= r is one
  // unsigned range check. Halfway cases are impossible for integral n.
#pragma clang loop unroll(disable)
  for (int i = 0; i < 4; ++i) {
    const uint32_t r = v - offset;
    const int32_t d = static_cast<int32_t>(n - r * r);
    const uint32_t diff = static_cast<uint32_t>(d) + r;
    if (diff - 1 < 2 * r) break;
    // The remaining residual is nonzero. Its sign selects +1 or -1.
    v += 1u - (static_cast<uint32_t>(d) >> 31) * 2u;
  }
  __builtin_memcpy(&x, &v, 4);
  return x;
#else
  return sqrtf(x);
#endif
}
#else
  inline float SqrtInline(float x) {
    float result;
    __asm ("vsqrt.f32 %0, %1" : "=w" (result) : "w" (x) );
    return result;
  }
#endif

// Share one out-of-line copy for the block-rate users. Noise also
// needs the inlined version while its coefficients are moving.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
__attribute__((noinline))
#endif
inline float Sqrt(float x) { return SqrtInline(x); }

inline int16_t SoftConvert(float x) {
  return Clip16(static_cast<int32_t>(SoftLimit(x * 0.5f) * 32768.0f));
}

}  // namespace stmlib

#endif  // STMLIB_UTILS_DSP_DSP_H_
