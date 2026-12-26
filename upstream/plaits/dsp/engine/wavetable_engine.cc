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
  cells_ = allocator->Allocate<Cell>(kTableSize);
  blend_waves_ = NULL;
}

PLAITS_COLD_INIT_ATTR void WavetableEngine::Reset() {
  
}

PLAITS_COLD_INIT_ATTR void WavetableEngine::LoadUserData(const uint8_t* user_data) {
  blend_waves_ = NULL;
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

// Keep the rounded update visible under relaxed FP. A small nonzero step
// can round back to the previous value on every sample of this block.
static inline bool Stationary(float previous, float next) {
#if defined(__clang__)
  __asm__("" : "+r"(next));
#endif
  return previous == next;
}

// While the position holds, so do the weights of the eight waves around it.
// Mix them once and keep the cubic of each table step: a sample then reads one
// step in place of eight.
__attribute__((noinline)) void WavetableEngine::Blend(
    const int16_t* const* waves, float x, float y, float z) {
  if (waves == blend_waves_ && x == blend_x_ && y == blend_y_ &&
      z == blend_z_) {
    return;
  }
  blend_waves_ = waves;
  blend_x_ = x;
  blend_y_ = y;
  blend_z_ = z;
  const int16_t* const* upper = waves + kMapStride;
  float xm1 = 0.0f;
  float x0 = 0.0f;
  float x1 = 0.0f;
  for (int i = -3; i < static_cast<int>(kTableSize); ++i) {
    const auto row = [&](const int16_t* const* w)
        __attribute__((always_inline)) {
      const int32_t left = w[0][i + 3];
      return static_cast<float>(left) +
          static_cast<float>(w[1][i + 3] - left) * x;
    };
    const float low = row(waves);
    const float high = row(upper);
    const float low_mix = low + (row(waves + 8) - low) * y;
    const float high_mix = high + (row(upper + 8) - high) * y;
    const float x2 = low_mix + (high_mix - low_mix) * z;
    if (i >= 0) {
      const float c = (x1 - xm1) * 0.5f;
      const float v = x0 - x1;
      const float w = c + v;
      const float a = w + v + (x2 - x0) * 0.5f;
      cells_[i].a = a;
      cells_[i].b = w + a;
      cells_[i].c = c;
      cells_[i].d = x0;
    }
    xm1 = x0;
    x0 = x1;
    x1 = x2;
  }
}

// The table is an integral. Its output level falls with the pitch, in table
// samples per frame, and the last factor fades the highest notes.
static inline float DifferenceGain(float f0) {
  return (1.0f / (f0 * 131072.0f)) * (0.95f * kTableSizeF - f0);
}

__attribute__((noinline)) void WavetableEngine::RenderBlend(
    float f0, float* out, float* aux, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // R3 applies the pitch fade before the division. Preserve that
  // rounding in both loops: AUX truncates the resulting main sample.
  const float gain = 0.95f * kTableSizeF - f0;
  const float denominator = f0 * 131072.0f;
#else
  const float gain = DifferenceGain(f0);
#endif
  const float cutoff = FiniteMin(f0, 1.0f);
  const Cell* const cells = cells_;
  Differentiator difference = diff_out_;
  float phase = phase_;
  // Select the output count once for the entire held run.
  const auto render = [&](bool with_aux) __attribute__((always_inline)) {
    float* const end = out + size;
    do {
      phase += f0;
      if (__builtin_expect(phase >= kTableSizeF, 0)) phase -= kTableSizeF;
      const int p = static_cast<int>(phase);
      const float f = phase - static_cast<float>(p);
      const Cell* const cell = cells + p;
      float mix = difference.Process(
          cutoff, ((cell->a * f - cell->b) * f + cell->c) * f + cell->d) * gain;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      {
#pragma clang fp reassociate(off)
        mix /= denominator;
      }
#endif
      *out++ = mix;
      if (with_aux) {
        *aux++ = static_cast<float>(static_cast<int>(mix * 32.0f)) / 32.0f;
      }
    } while (out != end);
  };
  if (aux) {
    render(true);
  } else {
    render(false);
  }
  phase_ = phase;
  diff_out_ = difference;
}

void WavetableEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = NoteToFrequency(parameters.note);
  
  float x = x_pre_lp_;
  float y = y_pre_lp_;
  float z = z_pre_lp_;
  ONE_POLE(x, parameters.timbre * 6.9999f, 0.2f);
  ONE_POLE(y, parameters.morph * 6.9999f, 0.2f);
  ONE_POLE(z, parameters.harmonics * 6.9999f, 0.05f);
  steady = false;
  const bool still = Stationary(x_pre_lp_, x) &&
      Stationary(y_pre_lp_, y) && Stationary(z_pre_lp_, z);
  x_pre_lp_ = x;
  y_pre_lp_ = y;
  z_pre_lp_ = z;
  
  const float quantization = FiniteMin(FiniteMax(z - 3.0f, 0.0f), 1.0f);
  const float lp_coefficient = FiniteMin(
      FiniteMax(2.0f * f0 * (4.0f - 3.0f * quantization), 0.01f), 0.1f);
  
  if (quantization > 0.0f) {
    x = Quantize(x, quantization);
    y = Quantize(y, quantization);
    z = Quantize(z, quantization);
  }
  if (parameters.skip & ENGINE_SKIP_AUX) aux = NULL;

  const float per_frame = 1.0f / static_cast<float>(size);
  // Keep phase and frequency in table samples. The exact factor 128
  // cancels between numerator and denominator of the gain.
  // The settled pitch is that of the divided step, to the last bit.
  const float f0_step =
      (f0 * kTableSizeF - previous_f0_) / static_cast<float>(size);
  const float x_step = (x - previous_x_) * per_frame;
  const float y_step = (y - previous_y_) * per_frame;
  const float z_step = (z - previous_z_) * per_frame;

  // Every step uses the same increment and filter coefficient throughout
  // the block. If all six updates of the position round back to their input,
  // only the pitch, the phase and the differentiation continue to advance.
  if (Stationary(previous_x_, previous_x_ + x_step) &&
      Stationary(previous_y_, previous_y_ + y_step) &&
      Stationary(previous_z_, previous_z_ + z_step) &&
      Stationary(x_lp_, Mac(x_lp_, previous_x_ - x_lp_, lp_coefficient)) &&
      Stationary(y_lp_, Mac(y_lp_, previous_y_ - y_lp_, lp_coefficient)) &&
      Stationary(z_lp_, Mac(z_lp_, previous_z_ - z_lp_, lp_coefficient))) {
    const int xi = static_cast<int>(x_lp_);
    const int yi = static_cast<int>(y_lp_);
    const int zi = static_cast<int>(z_lp_);
    Blend(wave_map_ + min(max(zi, 0), 7) * kMapStride + yi * 8 + xi,
          x_lp_ - static_cast<float>(xi), y_lp_ - static_cast<float>(yi),
          z_lp_ - static_cast<float>(zi));
    if (Stationary(previous_f0_, previous_f0_ + f0_step)) {
      steady = still;
      RenderBlend(previous_f0_, out, aux, size);
    } else {
      do {
        previous_f0_ += f0_step;
        RenderBlend(previous_f0_, out++, aux, 1);
        if (aux) ++aux;
      } while (--size);
    }
    return;
  }

  float f0_sample = previous_f0_;
  float x_target = previous_x_;
  float y_target = previous_y_;
  float z_target = previous_z_;
  float x_lp = x_lp_;
  float y_lp = y_lp_;
  float z_lp = z_lp_;
  float phase = phase_;
  Differentiator difference = diff_out_;
  const int16_t* const* const map = wave_map_;
  while (size--) {
    f0_sample += f0_step;
    x_target += x_step;
    y_target += y_step;
    z_target += z_step;
    x_lp = Mac(x_lp, x_target - x_lp, lp_coefficient);
    y_lp = Mac(y_lp, y_target - y_lp, lp_coefficient);
    z_lp = Mac(z_lp, z_target - z_lp, lp_coefficient);

    int xi = static_cast<int>(x_lp);
    int yi = static_cast<int>(y_lp);
    int zi = static_cast<int>(z_lp);
    const float x_fractional = x_lp - static_cast<float>(xi);
    const float y_fractional = y_lp - static_cast<float>(yi);
    const float z_fractional = z_lp - static_cast<float>(zi);
    if (__builtin_expect(static_cast<unsigned>(zi) > 7u, 0)) {
      zi = zi < 0 ? 0 : 7;
    }
    const int16_t* const* lo = map + zi * kMapStride + yi * 8 + xi;

    phase += f0_sample;
    if (__builtin_expect(phase >= kTableSizeF, 0)) phase -= kTableSizeF;
    const int p_integral = static_cast<int>(phase);
    const float p_fractional = phase - static_cast<float>(p_integral);

    const float xy0z0 = ReadRow(lo, p_integral, p_fractional, x_fractional);
    const float xy1z0 =
        ReadRow(lo + 8, p_integral, p_fractional, x_fractional, xy0z0);
    float mix = xy0z0 + xy1z0 * y_fractional;
    // The two middle banks of the folded map are the same.
    if (zi != kNumBanks - 1) {
      lo += kMapStride;
      const float xy0z1 = ReadRow(lo, p_integral, p_fractional, x_fractional);
      const float xy1z1 =
          ReadRow(lo + 8, p_integral, p_fractional, x_fractional, xy0z1);
      mix = Mac(mix, Mac(xy0z1, xy1z1, y_fractional, mix), z_fractional);
    }
    mix = difference.Process(FiniteMin(f0_sample, 1.0f), mix) *
        DifferenceGain(f0_sample);
    *out++ = mix;
    if (aux) {
      *aux++ = static_cast<float>(static_cast<int>(mix * 32.0f)) / 32.0f;
    }
  }
  previous_f0_ = f0_sample;
  previous_x_ = x_target;
  previous_y_ = y_target;
  previous_z_ = z_target;
  x_lp_ = x_lp;
  y_lp_ = y_lp;
  z_lp_ = z_lp;
  phase_ = phase;
  diff_out_ = difference;
}

}  // namespace plaits
