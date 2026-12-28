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
// Slope -> Waveshaper -> Wavefolder.

#include "plaits/dsp/engine/waveshaping_engine.h"

#include <algorithm>

#include "stmlib/utils/dsp.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/resources.h"

#if FM1_PLAITS_SINE_PAIRS
#define PLAITS_FOLD_KERNEL 1
#endif

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void WaveshapingEngine::Init(BufferAllocator* allocator) {
  steady = true;
  slope_.Init();
  triangle_.Init();
  previous_shape_ = 0.0f;
  previous_wavefolder_gain_ = 0.0f;
  previous_overtone_gain_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void WaveshapingEngine::Reset() {
  
}

// A large pulse-width change at very low pitch can put the integrated
// BLEP far outside the usual bipolar range. Beyond the int32 conversion
// range every finite binary32 value is an exact multiple of 256. Its
// wrapped table position and fractional part are therefore both zero.
static inline float ShaperPosition(float value) {
  return __builtin_expect(__builtin_fabsf(value) < 2147483648.0f, 1)
      ? value : 0.0f;
}

// Preserve the signed fractional interpolation of negative shaper
// positions. Only saturate a fold whose four-point stencil would leave
// the table. Truncation toward zero gives valid centers 0 through 512.
static inline float FoldPosition(float index) {
  static_assert(LUT_FOLD_SIZE == 516 && LUT_FOLD_2_SIZE == 516,
                "fold table geometry");
  if (__builtin_expect(index > -1.0f && index < 513.0f, 1)) {
    return index;
  }
  return index > 0.0f ? 512.0f : 0.0f;
}

struct FoldControls {
  const int16_t* a;
  const int16_t* b;
  float shape_fractional;
  float gain;
  float overtone_gain;
};

namespace {

// A value and the step to add before each run of samples.
struct Ramp {
  float value;
  float step;

  void Init(float previous, float next, size_t size) {
    value = previous;
    step = (next - previous) / static_cast<float>(size);
  }
  float Next() { return value += step; }
  bool holds() const {
    float next = value + step;
#if defined(__clang__)
    __asm__("" : "+r"(next));
#endif
    return next == value;
  }
};

struct FoldRamps {
  Ramp shape;
  Ramp gain;
  Ramp overtone_gain;
};

}  // namespace

static inline __attribute__((always_inline)) float ShapeToFold(
    float ws_index, const FoldControls& c) {
  MAKE_INTEGRAL_FRACTIONAL(ws_index);
  const int offset = ws_index_integral & 255;
  const int16_t* a = c.a + offset;
  const int16_t* b = c.b + offset;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep each address shared by the adjacent reads.
  __asm__("" : "+r"(a), "+r"(b));
#endif
  const float x = a[0] + (a[1] - a[0]) * ws_index_fractional;
  const float dy = (b[1] - b[0]) * ws_index_fractional;
  const float mix = x + ((b[0] + dy) - x) * c.shape_fractional;
  // Center the bipolar result in the 512-interval fold table.
  return mix * c.gain + 256.0f;
}

static __attribute__((noinline)) float BoundedFoldPosition(
    float ws_index, const FoldControls& c) {
  return FoldPosition(ShapeToFold(ShaperPosition(ws_index), c));
}

// InterpolateHermite with every coefficient doubled, and the factor of two
// taken back once in half_f. Only exact powers of two move, so each sum
// rounds as before.
static inline __attribute__((always_inline)) float FoldHermite(
    const float* table, float f, float half_f) {
#pragma clang fp reassociate(off)
  const float x0 = table[1];
  const float v = 2.0f * (x0 - table[2]);
  const float c = table[2] - table[0];
  const float w = c + v;
  const float a = w + v + (table[3] - x0);
  const float b_neg = w + a;
  return ((a * f - b_neg) * f + c) * half_f + x0;
}

// Fold a block of samples. The slope arrives in out as a position in the
// shaper tables and the triangle in aux as a sine phase. A block either
// moves, with one step of the ramps per sample, or shares one setting.
template<bool moving>
static __attribute__((noinline)) void Fold(
    FoldRamps* ramps, float* out, float* aux, size_t size) {
  float* const end = out + size;
  do {
    FoldControls c;
    const float shape = ramps->shape.Next() * 3.9999f;
    MAKE_INTEGRAL_FRACTIONAL(shape);
    c.a = lookup_table_i16_table[shape_integral];
    c.b = lookup_table_i16_table[shape_integral + 1];
    c.shape_fractional = shape_fractional;
    c.gain = ramps->gain.Next();
    c.overtone_gain = ramps->overtone_gain.Next();
    do {
      // A nonnegative shaper address interpolates between signed Q15
      // entries. The original gain has a 0.49 maximum, leaving headroom
      // at both ends after rounding the ramp. Test the sign
      // and the 2^31 conversion limit together in binary32. Negative
      // addresses extrapolate and need the full stencil check.
      const float position = *out;
      uint32_t bits;
      __builtin_memcpy(&bits, &position, sizeof bits);
      const float index = __builtin_expect(bits < 0x4f000000u, 1)
          ? ShapeToFold(position, c) : BoundedFoldPosition(position, c);
      MAKE_INTEGRAL_FRACTIONAL(index);
      const float half_f = index_fractional * 0.5f;
      *out++ = FoldHermite(lut_fold + index_integral, index_fractional, half_f);
      const float fold_2 = -FoldHermite(
          lut_fold_2 + index_integral, index_fractional, half_f);
      // The triangle arrives as a phase with 30 fractional bits. It stays
      // between 1/64 and 1 cycle, including the BLEP corrections, where
      // the conversion to an integer is exact.
      const float sine = SinePhaseWord(
          static_cast<uint32_t>(static_cast<int32_t>(*aux)) << 2);
      *aux++ = sine + (fold_2 - sine) * c.overtone_gain;
    } while (!moving && out != end);
  } while (moving && out != end);
}

#if PLAITS_FOLD_KERNEL
struct FoldKernel {
  uint32_t limit;
  const int16_t* a;
  const int16_t* b;
  float centre;
  float shape_fractional;
  float gain;
  const float* fold;
  const float* fold_2;
  float half;
  const float* sine;
  uintptr_t mirror;
  float overtone_gain;
  const FoldPair* main;
  uintptr_t aux_a;
  const float* aux_b;
  uint32_t zero;
};

static_assert(sizeof(FoldPair) == 8 &&
              __builtin_offsetof(FoldKernel, zero) == 60,
              "R3 fold coefficients and byte offsets");

// The held loop of Fold with both outputs. Operations and their rounding
// are those of Fold. Stops at the first position outside the direct range
// of the shaper. Check the end before fetching the following position,
// including on the shorter last pass when the sample count is odd.
static __attribute__((noinline)) float* FoldHeld(
    float* out, float** aux, const FoldKernel* kernel, float* end) {
  register float* r0 __asm__("r0") = out;
  register float* r1 __asm__("r1") = *aux;
  register const FoldKernel* r2 __asm__("r2") = kernel;
  register float* r8 __asm__("r8") = end;
  __asm__ volatile(
      "r6 = [r0+0]\n"
      "goto .Lfold_next%=\n"
      ".Lfold_more%=:\n"
      "r7 = r15 - r11 (f) #\n"
      "r6 = [r0+0]\n"
      "[r1++=4] = r7\n"
      ".Lfold_next%=:\n"
      "r14 = ftoi(r6) (trunc) #\n"
      "r3 = [r2+60]\n"
      "r9 = ftof(r6) (trunc) #\n"
      "r5 = [r2+4]\n"
      "r3 <= insert(r14, p:1, l:8) #\n"
      "r4 = [r1+0]\n"
      "r7 = r3 + r5 #\n"
      "r5 = [r2+8]\n"
      "r14 = ftoi(r4) (trunc) #\n"
      "r4 = [r2+36]\n"
      "r15_r14 <<= 11\n"
      "r5 = r3 + r5 #\n"
      "r3 = h[r7+0] (u)\n"
      "r9 = r6 - r9 (f) #\n"
      "r7 = h[r7+2] (u)\n"
      "r13 = utof(r14)\n"
      "r14 = sextra(r3, p:0, l:16) #\n"
      "r3 = [r2+12]\n"
      "r10 = sextra(r7, p:0, l:16) #\n"
      "r7 = h[r5+0] (u)\n"
      "r4 <= insert(r15, p:3, l:9) #\n"
      "r5 = h[r5+2] (u)\n"
      "r12 = sextra(r7, p:0, l:16)\n"
      "r10 = r10 - r14\n"
      "r15 = sextra(r5, p:0, l:16) #\n"
      "r7 = [r2+40]\n"
      "r10 = itof(r10) #\n"
      "r5 = [r4+4]\n"
      "r11 = r15 - r12 #\n"
      "r4 = [r4+0]\n"
      "r15 = r13 * r5 (f) #\n"
      "r5 = [r2+0]\n"
      "r13 = itof(r11)\n"
      "r15 = r4 + r15 (f)\n"
      "r11 = r10 * r9 (f)\n"
      "r10 = itof(r14) #\n"
      "r4 = [r2+52]\n"
      "r12 = itof(r12)\n"
      "r13 = r13 * r9 (f)\n"
      "if (r6 > r5) goto .Lfold_exit%=\n"
      "r13 = r12 + r13 (f)\n"
      "r11 = r10 + r11 (f) #\n"
      "r5 = [r2+16]\n"
      "r10 = r13 - r11 (f)\n"
      "r12 = r10 * r5 (f) #\n"
      "r5 = [r2+20]\n"
      "r11 = r11 + r12 (f) #\n"
      "r6 = [r2+48]\n"
      "r10 = r11 * r5 (f)\n"
      "r12 = r10 + r3 (f)\n"
      "r11 = ftoi(r12) (trunc) #\n"
      "r3 = [r2+56]\n"
      "r10 = r11 << 2\n"
      "r11 = r10 - r7\n"
      "r13 = r10 << 1\n"
      "r11 = abs(r11)\n"
      "r5 = r11 + r4 #\n"
      "r7 = [r2+28]\n"
      "r11 = ftof(r12) (trunc) #\n"
      "r4 = [r2+32]\n"
      "r12 = r12 - r11 (f)\n"
      "r7 = r10 + r7\n"
      "r3 = r10 + r3\n"
      "r6 = r13 + r6 #\n"
      "r5 = [r5+0]\n"
      "r13 = r12 * r4 (f) #\n"
      "r4 = [r2+24]\n"
      "r11 = r5 * r12 (f) #\n"
      "r3 = [r3+0]\n"
      "r5 = r10 + r4 #\n"
      "r4 = [r6+0]\n"
      "r10 = r11 - r3 (f) #\n"
      "r3 = [r7+0]\n"
      "r10 = r10 * r12 (f) #\n"
      "r6 = [r6+4]\n"
      "r11 = r4 * r12 (f) #\n"
      "r4 = [r7+8]\n"
      "r11 = r11 - r6 (f) #\n"
      "r6 = [r5+0]\n"
      "r9 = r4 - r3 (f) #\n"
      "r3 = [r5+8]\n"
      "r12 = r11 * r12 (f)\n"
      "r11 = r3 - r6 (f) #\n"
      "r5 = [r5+4]\n"
      "r11 = r12 + r11 (f) #\n"
      "r6 = [r2+44]\n"
      "r12 = r10 + r9 (f)\n"
      "r10 = r12 * r13 (f) #\n"
      "r7 = [r7+4]\n"
      "r13 = r11 * r13 (f)\n"
      "r5 = r13 + r5 (f)\n"
      "r13 = r10 + r7 (f) #\n"
      "[r0++=4] = r5\n"
      "r10 = r13 + r15 (f)\n"
      "r11 = r10 * r6 (f)\n"
      "if (r0 == r8) goto .Lfold_last%=\n"
      "r7 = r15 - r11 (f) #\n"
      "r6 = [r0+0]\n"
      "[r1++=4] = r7\n"
      "r14 = ftoi(r6) (trunc) #\n"
      "r3 = [r2+60]\n"
      "r9 = ftof(r6) (trunc) #\n"
      "r5 = [r2+4]\n"
      "r3 <= insert(r14, p:1, l:8) #\n"
      "r4 = [r1+0]\n"
      "r7 = r3 + r5 #\n"
      "r5 = [r2+8]\n"
      "r14 = ftoi(r4) (trunc) #\n"
      "r4 = [r2+36]\n"
      "r15_r14 <<= 11\n"
      "r5 = r3 + r5 #\n"
      "r3 = h[r7+0] (u)\n"
      "r9 = r6 - r9 (f) #\n"
      "r7 = h[r7+2] (u)\n"
      "r13 = utof(r14)\n"
      "r14 = sextra(r3, p:0, l:16) #\n"
      "r3 = [r2+12]\n"
      "r10 = sextra(r7, p:0, l:16) #\n"
      "r7 = h[r5+0] (u)\n"
      "r4 <= insert(r15, p:3, l:9) #\n"
      "r5 = h[r5+2] (u)\n"
      "r12 = sextra(r7, p:0, l:16)\n"
      "r10 = r10 - r14\n"
      "r15 = sextra(r5, p:0, l:16) #\n"
      "r7 = [r2+40]\n"
      "r10 = itof(r10) #\n"
      "r5 = [r4+4]\n"
      "r11 = r15 - r12 #\n"
      "r4 = [r4+0]\n"
      "r15 = r13 * r5 (f) #\n"
      "r5 = [r2+0]\n"
      "r13 = itof(r11)\n"
      "r15 = r4 + r15 (f)\n"
      "r11 = r10 * r9 (f)\n"
      "r10 = itof(r14) #\n"
      "r4 = [r2+52]\n"
      "r12 = itof(r12)\n"
      "r13 = r13 * r9 (f)\n"
      "if (r6 > r5) goto .Lfold_exit%=\n"
      "r13 = r12 + r13 (f)\n"
      "r11 = r10 + r11 (f) #\n"
      "r5 = [r2+16]\n"
      "r10 = r13 - r11 (f)\n"
      "r12 = r10 * r5 (f) #\n"
      "r5 = [r2+20]\n"
      "r11 = r11 + r12 (f) #\n"
      "r6 = [r2+48]\n"
      "r10 = r11 * r5 (f)\n"
      "r12 = r10 + r3 (f)\n"
      "r11 = ftoi(r12) (trunc) #\n"
      "r3 = [r2+56]\n"
      "r10 = r11 << 2\n"
      "r11 = r10 - r7\n"
      "r13 = r10 << 1\n"
      "r11 = abs(r11)\n"
      "r5 = r11 + r4 #\n"
      "r7 = [r2+28]\n"
      "r11 = ftof(r12) (trunc) #\n"
      "r4 = [r2+32]\n"
      "r12 = r12 - r11 (f)\n"
      "r7 = r10 + r7\n"
      "r3 = r10 + r3\n"
      "r6 = r13 + r6 #\n"
      "r5 = [r5+0]\n"
      "r13 = r12 * r4 (f) #\n"
      "r4 = [r2+24]\n"
      "r11 = r5 * r12 (f) #\n"
      "r3 = [r3+0]\n"
      "r5 = r10 + r4 #\n"
      "r4 = [r6+0]\n"
      "r10 = r11 - r3 (f) #\n"
      "r3 = [r7+0]\n"
      "r10 = r10 * r12 (f) #\n"
      "r6 = [r6+4]\n"
      "r11 = r4 * r12 (f) #\n"
      "r4 = [r7+8]\n"
      "r11 = r11 - r6 (f) #\n"
      "r6 = [r5+0]\n"
      "r9 = r4 - r3 (f) #\n"
      "r3 = [r5+8]\n"
      "r12 = r11 * r12 (f)\n"
      "r11 = r3 - r6 (f) #\n"
      "r5 = [r5+4]\n"
      "r11 = r12 + r11 (f) #\n"
      "r6 = [r2+44]\n"
      "r12 = r10 + r9 (f)\n"
      "r10 = r12 * r13 (f) #\n"
      "r7 = [r7+4]\n"
      "r13 = r11 * r13 (f)\n"
      "r5 = r13 + r5 (f)\n"
      "r13 = r10 + r7 (f) #\n"
      "[r0++=4] = r5\n"
      "r10 = r13 + r15 (f)\n"
      "r11 = r10 * r6 (f)\n"
      "if (r0 != r8) goto .Lfold_more%=\n"
      ".Lfold_last%=:\n"
      "r7 = r15 - r11 (f)\n"
      "[r1++=4] = r7\n"
      ".Lfold_exit%=:\n"
      : "+r"(r0), "+r"(r1)
      : "r"(r2), "r"(r8)
      : "r3", "r4", "r5", "r6", "r7", "r9", "r10", "r11", "r12", "r13",
        "r14", "r15", "cc", "memory");
  *aux = r1;
  return r0;
}

static __attribute__((noinline)) void FoldHeldBlock(
    FoldRamps* ramps, float* out, float* aux, size_t size) {
  // The ramps hold their values, so none of them needs to step.
  const float shape = ramps->shape.value * 3.9999f;
  MAKE_INTEGRAL_FRACTIONAL(shape);
  // Index i and 509-i share AUX's cubic coefficient. FoldHeld forms the
  // byte offset abs(4*i - 1018) - 2, i.e. 4*(254-i) below 255 and
  // 4*(i-255) from 255 on. Only the resulting aligned address is read.
  constexpr uintptr_t mirror = 509 * sizeof(float) / 2;
  const FoldKernel kernel = {
    0x4effffffu,
    lookup_table_i16_table[shape_integral],
    lookup_table_i16_table[shape_integral + 1],
    256.0f, shape_fractional, ramps->gain.value,
    lut_fold, lut_fold_2, 0.5f, fm1_sine_pairs, mirror,
    ramps->overtone_gain.value, fold_main,
    reinterpret_cast<uintptr_t>(fold_a) - sizeof(float) / 2, fold_b, 0
  };
  float* const end = out + size;
  // The kernel needs at least one sample. The one it stops at may be the last.
  do {
    out = FoldHeld(out, &aux, &kernel, end);
    if (out != end) Fold<true>(ramps, out++, aux++, 1);
  } while (out != end);
}
#endif

// Match the original scaling of the bipolar oscillator on both paths.
template<bool triangle, int gain, int offset>
static __attribute__((noinline)) void RenderScaled(
    Oscillator* oscillator, float frequency, float pw, float* out, size_t size) {
  if (oscillator->TryShaperHeld<triangle, gain, offset>(
          frequency, pw, out, size)) {
    return;
  }
  oscillator->RenderShaper<triangle>(frequency, pw, out, size);
  for (size_t i = 0; i < size; ++i) out[i] = out[i] * gain + offset;
}

static inline __attribute__((always_inline)) float Tame(
    float f0, float harmonics, float order) {
  f0 *= harmonics;
  float max_f = 0.5f / order;
  float max_amount = 1.0f - (f0 - max_f) / (0.5f - max_f);
  max_amount = FiniteClamp(max_amount, 0.0f, 1.0f);
  return max_amount * max_amount * max_amount;
}

PLAITS_COMPACT void WaveshapingEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float root = parameters.note;
  
  const float f0 = NoteToFrequency(root);
  const float pw = parameters.morph * 0.45f + 0.5f;
  
  // Start from bandlimited slope signal.
  RenderScaled<false, 127, 128>(&slope_, f0, pw, out, size);
  RenderScaled<true, 1 << 28, 1 << 29>(&triangle_, f0, 0.5f, aux, size);

  if (!size) return;

  // Try to estimate how rich the spectrum is, and reduce the range of the
  // waveshaping control accordingly.
  const float slope = 3.0f + __builtin_fabsf(parameters.morph - 0.5f) * 5.0f;
  const float shape_amount = __builtin_fabsf(parameters.harmonics - 0.5f) * 2.0f;
  const float shape_amount_attenuation = Tame(f0, slope, 16.0f);
  const float wavefolder_gain = parameters.timbre;
  const float wavefolder_gain_attenuation = Tame(
      f0,
      slope * (3.0f + shape_amount * shape_amount_attenuation * 5.0f),
      12.0f);
  
  // Apply waveshaper / wavefolder.
  FoldRamps ramps;
  ramps.shape.Init(
      previous_shape_,
      0.5f + (parameters.harmonics - 0.5f) * shape_amount_attenuation,
      size);
  // Ramp in fold table units. The Q15 normalization and table size
  // combine to 512 / 32768. Scaling by this power of two preserves the
  // rounded increments and additions over the gain range.
  ramps.gain.Init(
      previous_wavefolder_gain_,
      (0.03f + 0.46f * wavefolder_gain * wavefolder_gain_attenuation) *
          (1.0f / 64.0f),
      size);
  const float overtone_gain = parameters.timbre * (2.0f - parameters.timbre);
  ramps.overtone_gain.Init(
      previous_overtone_gain_,
      overtone_gain * (2.0f - overtone_gain),
      size);
  const bool held = ramps.shape.holds() && ramps.gain.holds() &&
      ramps.overtone_gain.holds();
  if (held) {
#if PLAITS_FOLD_KERNEL
    FoldHeldBlock(&ramps, out, aux, size);
#else
    Fold<false>(&ramps, out, aux, size);
#endif
  } else {
    Fold<true>(&ramps, out, aux, size);
  }
  previous_shape_ = ramps.shape.value;
  previous_wavefolder_gain_ = ramps.gain.value;
  previous_overtone_gain_ = ramps.overtone_gain.value;
}

}  // namespace plaits
