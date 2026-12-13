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
// 8x8x3 wave terrain.

#include "plaits/dsp/engine/wavetable_engine.h"

#include <algorithm>

#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

const int kNumBanks = 4;
const int kNumWavesPerBank = 64;
const int kNumWaves = 192;
const int kNumCustomWaves = 15;

// Every Z plane carries its own nine neighbors for X/Y at the upper
// endpoint. Laying out the folded planes in playback order makes both
// banks accessible from one index, including the reversed half.
const int kMapTail = 9;
const int kMapStride = kNumWavesPerBank + kMapTail;
const int kMapPlanes = 2 * kNumBanks + 1;

const size_t kTableSize = 128;
const float kTableSizeF = float(kTableSize);

PLAITS_COLD_INIT_ATTR void WavetableEngine::Init(BufferAllocator* allocator) {
  phase_ = 0.0f;

  x_lp_ = 0.0f;
  y_lp_ = 0.0f;
  z_lp_ = 0.0f;
  
  x_pre_lp_ = 0.0f;
  y_pre_lp_ = 0.0f;
  z_pre_lp_ = 0.0f;

  previous_x_ = 0.0f;
  previous_y_ = 0.0f;
  previous_z_ = 0.0f;
  previous_f0_ = a0 * kTableSizeF;

  diff_out_.Init();
  
  wave_map_ = allocator->Allocate<const int16_t*>(kMapPlanes * kMapStride);
}

PLAITS_COLD_INIT_ATTR void WavetableEngine::Reset() {
  
}

void WavetableEngine::LoadUserData(const uint8_t* user_data) {
  for (int bank = 0; bank < kNumBanks; ++bank) {
    for (int wave = 0; wave < kNumWavesPerBank; ++wave) {
      int i = bank * kNumWavesPerBank + wave;

      int w = i;
      if (bank == kNumBanks - 1) {
        w = user_data ? user_data[wave] : (w * 101 % kNumWaves);
      }

      const int16_t* base = wav_integrated_waves;
      if (w >= kNumWaves) {
        base = (const int16_t*)(user_data + 64);
        w = min(w - kNumWaves, kNumCustomWaves);
      }
      wave_map_[bank * kMapStride + wave] =
          base + size_t(w) * (kTableSize + 4);
    }
  }
  // X/Y at the far edge reads into the next bank. The last bank
  // repeats its last row and final sample.
  for (int bank = 0; bank < kNumBanks - 1; ++bank) {
    auto next = wave_map_ + (bank + 1) * kMapStride;
    std::copy(next, next + kMapTail, next - kMapTail);
  }
  auto end = wave_map_ + kNumBanks * kMapStride - kMapTail;
  std::copy(end - 8, end, end);
  end[8] = end[-1];

  for (int bank = 0; bank < kNumBanks; ++bank) {
    auto src = wave_map_ + bank * kMapStride;
    auto dest = wave_map_ + (2 * kNumBanks - 1 - bank) * kMapStride;
    std::copy(src, src + kMapStride, dest);
  }
  // The upper Z endpoint mirrors bank zero and wraps back to the
  // beginning of bank zero for its nine neighbors.
  auto upper = wave_map_ + (kMapPlanes - 1) * kMapStride;
  std::copy(wave_map_, wave_map_ + kNumWavesPerBank, upper);
  std::copy(wave_map_, wave_map_ + kMapTail, upper + kNumWavesPerBank);
}

inline float Clamp(float x, float amount) {
  x = x - 0.5f;
  x *= amount;
  x = FiniteClamp(x, -0.5f, 0.5f);
  x += 0.5f;
  return x;
}

static inline float Quantize(float x, float amount) {
  MAKE_INTEGRAL_FRACTIONAL(x);
  x_fractional += amount * (Clamp(x_fractional, 16.0f) - x_fractional);
  return static_cast<float>(x_integral) + x_fractional;
}

// The four int16 samples yield exactly representable doubled coefficients.
// Carry that factor of two through Horner's first two rounded stages, then
// remove it in the third product. This also holds for full-range user waves.
#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
static inline float ReadCubic(
    const int16_t* wave, int p, float f, float bias = 0.0f) {
  wave += p;
  const int xm1 = wave[0];
  const int x0 = wave[1];
  const int x1 = wave[2];
  const int x2 = wave[3];
  const int v = x0 - x1;
  const int c2 = x1 - xm1;
  const int twice_v = 2 * v;
  const int a2 = (x2 - xm1) + twice_v + v;
  const int b2 = c2 + twice_v + a2;
  const float result = ((a2 * f - b2) * f + c2) * (f * 0.5f);
  return (result + x0) - bias;
}
#endif

static inline float Mac(float x, float y, float z, float bias = 0.0f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Always round the bias subtraction before adding the product.
#pragma clang fp reassociate(off) contract(off)
  return (x - bias) + y * z;
#else
  return (x + y * z) - bias;
#endif
}

static inline __attribute__((always_inline)) float ReadRow(
    const int16_t* const* waves, int p, float f, float x, float bias = 0.0f) {
  const int16_t* left = waves[0];
  const int16_t* right = waves[1];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Fetch adjacent wave addresses together before reading their samples.
  __asm__("" : "+r"(left), "+r"(right));
  // A pre-indexed first load advances each pointer by 2 * p bytes.
  // Begin the right-hand loads as left-hand Horner products complete.
  // Both cubics keep full-width integer differences for custom waves.
  // On the left, %0..%3 hold the four taps. %4 becomes v, %3 becomes a2,
  // %0 becomes b2, %2 becomes c2 and %1 returns the left sample.
  // On the right, %4, %3, %0, %5 hold the taps. Reuse the spent pointer
  // registers for b2 and a2. Schedule the right Horner steps separately.
  int a2, b2, c2, x0, scratch;
  float left_sample;
  __asm__ volatile(
      "%0 = h[++%4=%8] (s)\n"
      "%1 = h[%4+2] (s)\n"
      "%2 = h[%4+4] (s)\n"
      "%3 = h[%4+6] (s)\n"
      "%4 = %1 - %2\n"
      "%2 -= %0\n"
      "%3 -= %0\n"
      "%0 = %4 << 1\n"
      "%3 += %4\n"
      "%3 += %0\n"
      "%0 += %2\n"
      "%0 += %3\n"
      "%3 = itof(%3)\n"
      "%0 = itof(%0)\n"
      "%2 = itof(%2)\n"
      "%3 = %3 * %6 (f)\n"
      "%1 = itof(%1)\n"
      "%4 = h[++%5=%8] (s)\n"
      "%0 = %0 - %3 (f)\n"
      "%3 = h[%5+2] (s)\n"
      "%0 = %0 * %6 (f)\n"
      "%2 = %2 - %0 (f)\n"
      "%0 = h[%5+4] (s)\n"
      "%2 = %2 * %7 (f)\n"
      "%5 = h[%5+6] (s)\n"
      "%1 = %1 + %2 (f)\n"
      "%2 = %3 - %0\n"
      "%0 -= %4\n"
      "%5 -= %4\n"
      "%4 = %2 << 1\n"
      "%5 += %2\n"
      "%5 += %4\n"
      "%4 += %0\n"
      "%4 += %5"
      : "=&r"(c2), "=&r"(left_sample), "=&r"(scratch), "=&r"(x0),
        "=&r"(b2), "=&r"(a2)
      : "r"(f), "r"(f * 0.5f), "r"(p * 2), "4"(left), "5"(right)
      : "memory", "cc");
  float product, t, h, result;
  __asm__("%0 = %1 * %2 (f)" : "=r"(product) : "r"(float(a2)), "r"(f));
  __asm__("%0 = %1 - %2 (f)" : "=r"(t) : "r"(float(b2)), "r"(product));
  __asm__("%0 = %1 * %2 (f)" : "=r"(product) : "r"(t), "r"(f));
  __asm__("%0 = %1 - %2 (f)" : "=r"(h) : "r"(float(c2)), "r"(product));
  // Subtract the preceding wave before adding the last product.
  __asm__("%0 = %1 * %2 (f)" : "=r"(product) : "r"(h), "r"(f * 0.5f));
  __asm__("%0 = %1 + %2 (f)" : "=r"(result)
          : "r"(x0 - left_sample), "r"(product));
  return Mac(left_sample, result, x, bias);
#else
  float a = ReadCubic(left, p, f);
  float b = ReadCubic(right, p, f, a);
  return Mac(a, b, x, bias);
#endif
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Keep the rounded update visible under relaxed FP. A small nonzero step
// can round back to the previous value on every sample of this block.
static inline bool Stationary(float previous, float next) {
  __asm__("" : "+r"(next));
  return previous == next;
}
#endif

void WavetableEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = NoteToFrequency(parameters.note);
  
  ONE_POLE(x_pre_lp_, parameters.timbre * 6.9999f, 0.2f);
  ONE_POLE(y_pre_lp_, parameters.morph * 6.9999f, 0.2f);
  ONE_POLE(z_pre_lp_, parameters.harmonics * 6.9999f, 0.05f);
  
  float x = x_pre_lp_;
  float y = y_pre_lp_;
  float z = z_pre_lp_;
  
  const float quantization = FiniteMin(FiniteMax(z - 3.0f, 0.0f), 1.0f);
  const float lp_coefficient = FiniteMin(
      FiniteMax(2.0f * f0 * (4.0f - 3.0f * quantization), 0.01f), 0.1f);
  
  if (quantization > 0.0f) {
    x = Quantize(x, quantization);
    y = Quantize(y, quantization);
    z = Quantize(z, quantization);
  }
  ParameterInterpolator x_modulation(&previous_x_, x, size);
  ParameterInterpolator y_modulation(&previous_y_, y, size);
  ParameterInterpolator z_modulation(&previous_z_, z, size);

  // Keep phase and frequency in table samples. The exact factor 128
  // cancels between numerator and denominator of the gain.
  ParameterInterpolator f0_modulation(&previous_f0_, f0 * kTableSizeF, size);

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Every step uses the same increment and filter coefficient throughout
  // the block. If all seven updates round back to their input, reuse the
  // same location while phase and differentiation continue to advance.
  const bool stationary =
      Stationary(previous_f0_, f0_modulation.subsample(1.0f)) &&
      Stationary(previous_x_, x_modulation.subsample(1.0f)) &&
      Stationary(previous_y_, y_modulation.subsample(1.0f)) &&
      Stationary(previous_z_, z_modulation.subsample(1.0f)) &&
      x_lp_ == Mac(x_lp_, previous_x_ - x_lp_, lp_coefficient) &&
      y_lp_ == Mac(y_lp_, previous_y_ - y_lp_, lp_coefficient) &&
      z_lp_ == Mac(z_lp_, previous_z_ - z_lp_, lp_coefficient);
#else
  const bool stationary = false;
#endif
  float f0_sample;
  int z_integral;
  float x_fractional, y_fractional, z_fractional;
  const int16_t* const* lo;
  if (stationary) {
    f0_sample = previous_f0_;
    const int x_integral = static_cast<int>(x_lp_);
    const int y_integral = static_cast<int>(y_lp_);
    const int z_cell = static_cast<int>(z_lp_);
    z_integral = min(max(z_cell, 0), 7);
    x_fractional = x_lp_ - float(x_integral);
    y_fractional = y_lp_ - float(y_integral);
    z_fractional = z_lp_ - float(z_cell);
    lo = wave_map_ + z_integral * kMapStride +
        y_integral * 8 + x_integral;
  }
  while (size--) {
    if (__builtin_expect(!stationary, 1)) {
      f0_sample = f0_modulation.Next();

      x_lp_ = Mac(x_lp_, x_modulation.Next() - x_lp_, lp_coefficient);
      y_lp_ = Mac(y_lp_, y_modulation.Next() - y_lp_, lp_coefficient);
      z_lp_ = Mac(z_lp_, z_modulation.Next() - z_lp_, lp_coefficient);

      const float x = x_lp_;
      const float y = y_lp_;
      const float z = z_lp_;

      int x_integral = static_cast<int>(x);
      int y_integral = static_cast<int>(y);
      z_integral = static_cast<int>(z);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Issue independent conversions before consuming any of them.
      __asm__("" : "+r"(x_integral), "+r"(y_integral),
                   "+r"(z_integral));
#endif
      float xi = x_integral;
      float yi = y_integral;
      float zi = z_integral;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      __asm__("" : "+r"(xi), "+r"(yi), "+r"(zi));
#endif
      x_fractional = x - xi;
      y_fractional = y - yi;
      z_fractional = z - zi;

      if (__builtin_expect(static_cast<unsigned>(z_integral) > 7u, 0)) {
        z_integral = z_integral < 0 ? 0 : 7;
      }
      lo = wave_map_ + z_integral * kMapStride +
          y_integral * 8 + x_integral;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Finish the fractions before the cubic reads.
      __asm__("" : "+r"(z_fractional), "+r"(x_fractional), "+r"(y_fractional),
                   "+r"(lo));
#endif
    }

    phase_ += f0_sample;
    if (phase_ >= kTableSizeF) {
      phase_ -= kTableSizeF;
    }

    const int p_integral = static_cast<int>(phase_);
    const float p_fractional = phase_ - static_cast<float>(p_integral);
    const int16_t* const* hi = lo + kMapStride;
    float xy0z0 = ReadRow(
        lo, p_integral, p_fractional, x_fractional);
    float xy1z0 = ReadRow(
        lo + 8, p_integral, p_fractional, x_fractional, xy0z0);

    float dy = xy1z0 * y_fractional;
    float xyz0 = xy0z0 + dy;
    float mix;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(z_integral == kNumBanks - 1, 0)) {
      // The folded banks are identical. Keep the rounding residue of
      // the R3 interpolation, which subtracts xyz0 before adding dy.
      __asm__("" : "+r"(xyz0));
      float base = xy0z0 - xyz0;
      __asm__("" : "+r"(base));
      mix = xyz0 + (base + dy) * z_fractional;
    } else
#endif
    {
      float xy0z1 = ReadRow(
          hi, p_integral, p_fractional, x_fractional);
      float xy1z1 = ReadRow(
          hi + 8, p_integral, p_fractional, x_fractional, xy0z1);

      float xyz1 = Mac(xy0z1, xy1z1, y_fractional, xyz0);

      mix = Mac(xyz0, xyz1, z_fractional);
    }
    const float gain = (1.0f / (f0_sample * 131072.0f)) *
        (0.95f * kTableSizeF - f0_sample);
    const float cutoff = FiniteMin(f0_sample, 1.0f);
    mix = diff_out_.Process(cutoff, mix) * gain;
    *out++ = mix;
    *aux++ = static_cast<float>(static_cast<int>(mix * 32.0f)) / 32.0f;
  }
}

}  // namespace plaits
