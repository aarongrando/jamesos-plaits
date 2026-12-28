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
// Simple sine oscillator (wavetable) + fast sine oscillator (magic circle).
//
// The fast implementation might glitch a bit under heavy modulations of the
// frequency.

#ifndef PLAITS_DSP_OSCILLATOR_SINE_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_SINE_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/rsqrt.h"

#include "plaits/dsp/dsp.h"
#include "plaits/resources.h"

namespace plaits {
  
const float kSineLUTSize = 512.0f;
const size_t kSineLUTQuadrature = 128;
const size_t kSineLUTBits = 9;

// On R3 keep the two sine table bases separate. Both samples then
// use the same scaled index without a second address calculation.
inline float SineNextTap(int index) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  const float* second = lut_sine + 1;
  __asm__("" : "+r"(second));
  return second[index];
#else
  return lut_sine[index + 1];
#endif
}

// Safe for phase >= 0.0f, will wrap.
#if defined(FM1_HARMONIC_RAM_TU) || defined(FM1_HARMONIC_TRIPLE_RAM_TU)
__attribute__((always_inline))
#endif
inline float Sine(float phase) {
  return stmlib::InterpolateWrap(lut_sine, phase, kSineLUTSize);
}

// For oscillators with bounded phase (0 <= phase < 2^22 cycles).
// Scaling first preserves the fractional cell because the table length
// is a power of two. A mask replaces the second float-to-int conversion.
template<bool separate_taps>
inline float ReadWrappedSine(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  const float cell = phase * kSineLUTSize;
  MAKE_INTEGRAL_FRACTIONAL(cell);
  const int index = cell_integral & ((1 << kSineLUTBits) - 1);
  const float a = lut_sine[index];
  const float b = separate_taps ? SineNextTap(index) : lut_sine[index + 1];
  return a + (b - a) * cell_fractional;
#else
  return Sine(phase);
#endif
}

inline float SineWrappedCell(float phase) {
  return ReadWrappedSine<false>(phase);
}

// Potentially unsafe, if phase >= 1.25.
#if defined(FM1_HARMONIC_RAM_TU) || defined(FM1_HARMONIC_TRIPLE_RAM_TU)
__attribute__((always_inline))
#endif
inline float SineNoWrap(float phase) {
  return stmlib::Interpolate(lut_sine, phase, kSineLUTSize);
}

// Linear interpolation from a modulo-2^32 phase accumulator.
template<bool native_fraction = false>
inline __attribute__((always_inline)) float SinePhaseWord(uint32_t phase) {
  uint32_t integral = phase >> (32 - kSineLUTBits);
#if defined(FM1_DEVICE) && FM1_SIX_OP_SINE_SLOPE_TABLE
  // Keep the nine-bit index separate from the fractional phase.
  __asm__("" : "+r"(integral));
#endif
  float fraction_bits;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Pin the unsigned conversion for the oversampled two-operator loop.
  // The six-operator callbacks prefer the compiler's usual scheduling.
  if (native_fraction) {
    __asm__("%0 = utof(%1)" : "=r"(fraction_bits)
        : "r"(phase << kSineLUTBits));
  } else
#endif
  {
    fraction_bits = static_cast<float>(phase << kSineLUTBits);
  }
#if FM1_PLAITS_SINE_PAIRS
  const float* pair = fm1_sine_pairs + 2 * integral;
  __asm__("" : "+r"(pair));
  return pair[0] + pair[1] * fraction_bits;
#else
  float a = lut_sine[integral];
#if FM1_SIX_OP_SINE_SLOPE_TABLE
#if FM1_SIX_OP_SINE_SLOPE_TEST
  if (!fm1_sine_slopes_test_enabled) {
    float b = lut_sine[integral + 1];
    return a + (b - a) * (fraction_bits / 4294967296.0f);
  }
#endif
  const float slope = fm1_sine_slopes[integral];
#if FM1_PLAITS_SCALE_SINE_SLOPES
  return a + slope * fraction_bits;
#else
  return a + slope * (fraction_bits / 4294967296.0f);
#endif
#else
  float b = lut_sine[integral + 1];
  return a + (b - a) * (fraction_bits / 4294967296.0f);
#endif
#endif
}

// The grain and Swarm phases here already carry a positive offset.
// A binary32 phase in [1/32, 8) has at most 28 fractional bits, and
// scaling by 2^28 fits a signed word. Drop whole cycles in the unsigned
// shift and reuse the same sine slope and interpolation as FM.
template<bool separate_taps>
inline float ReadOffsetSine(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
  const uint32_t word = static_cast<int32_t>(phase * 268435456.0f);
  return SinePhaseWord(word << 4);
#else
  return ReadWrappedSine<separate_taps>(phase);
#endif
}

// Some external six-operator patches exceed the usual modulation range.
// Saturate the scaled phase before discarding whole cycles, as the R3
// kernels do. Casting an out-of-range float to uint32_t is undefined.
inline __attribute__((always_inline)) uint32_t PhaseModulationWord(float scaled) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  uint32_t word;
  __asm__("%0 = ftou(%1) (trunc)" : "=r"(word) : "r"(scaled));
  return word;
#else
  return scaled >= 4294967296.0f ? UINT32_MAX
      : scaled > 0.0f ? static_cast<uint32_t>(scaled) : 0u;
#endif
}

// With positive or negative phase modulation up to an index of 32.
#if defined(FM1_DEVICE)
__attribute__((always_inline))
#endif
inline float SinePM(uint32_t phase, float pm, bool keep_phase_word = false) {
  const float max_uint32 = 4294967296.0f;
  const int max_index = 32;
  const float offset = float(max_index);
  const float scale = max_uint32 / float(max_index * 2);

  phase += PhaseModulationWord((pm + offset) * scale) * max_index * 2;

  // R3 otherwise maintains separate induction variables for the index and
  // fraction of a modulated FM operator. Both use this same modulo-32-bit word.
#if defined(__GNUC__)
  if (keep_phase_word) {
    __asm__("" : "+r"(phase));
  }
#endif
  return SinePhaseWord(phase);
}

// Direct lookup without interpolation.
inline float SineRaw(uint32_t phase) {
  return lut_sine[phase >> (32 - kSineLUTBits)];
}

class SineOscillator {
 public:
  SineOscillator() { }
  ~SineOscillator() { }

  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    amplitude_ = 0.0f;
  }
  
  inline float Next(float frequency) {
    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }
    
    phase_ += frequency;
    if (phase_ >= 1.0f) {
      phase_ -= 1.0f;
    }
    
    return SineNoWrap(phase_);
  }
  
  inline void Next(float frequency, float amplitude, float* sin, float* cos) {
    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }
    
    phase_ += frequency;
    if (phase_ >= 1.0f) {
      phase_ -= 1.0f;
    }
    
    *sin = amplitude * SineNoWrap(phase_);
    *cos = amplitude * SineNoWrap(phase_ + 0.25f);
  }
  
  void Render(float frequency, float amplitude, float* out, size_t size) {
    RenderInternal<true>(frequency, amplitude, out, size);
  }
  
  void Render(float frequency, float* out, size_t size) {
    RenderInternal<false>(frequency, 1.0f, out, size);
  }

 private:
  template<bool additive>
  void RenderInternal(
      float frequency, float amplitude, float* out, size_t size) {
    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator am(&amplitude_, amplitude, size);

    while (size--) {
      phase_ += fm.Next();
      if (phase_ >= 1.0f) {
        phase_ -= 1.0f;
      }
      float s = SineNoWrap(phase_);
      if (additive) {
        *out++ += am.Next() * s;
      } else {
        *out++ = s;
      }
    }
  }
  
  // Oscillator state.
  float phase_;

  // For interpolation of parameters.
  float frequency_;
  float amplitude_;
  
  DISALLOW_COPY_AND_ASSIGN(SineOscillator);
};

class FastSineOscillator {
 public:
  FastSineOscillator() { }
  ~FastSineOscillator() { }

  void Init() {
    x_ = 1.0f;
    y_ = 0.0f;
    epsilon_ = 0.0f;
    amplitude_ = 0.0f;
  }
  
  enum Mode {
    NORMAL,
    ADDITIVE,
    QUADRATURE
  };
  
  static inline float Fast2Sin(float f) {
    // In theory, epsilon = 2 sin(pi f)
    // Here, to avoid the call to sinf, we use a 3rd order polynomial
    // approximation, which looks like a Taylor expansion, but with a
    // correction term to give a good trade-off between average error
    // (1.13 cents) and maximum error (7.33 cents) when generating sinewaves
    // in the 16 Hz to 16kHz range (with sr = 48kHz).
    const float f_pi = f * float(M_PI);
    return f_pi * (2.0f - (2.0f * 0.96f / 6.0f) * f_pi * f_pi);
  }
  
  void Render(float frequency, float* out, size_t size) {
    RenderInternal<NORMAL>(frequency, 1.0f, out, NULL, size);
  }
  
  // On twelve-frame R3 calls a null mix still advances both ramps.
  // Swarm can then resume AUX on any block without a discontinuity.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  void Render(float frequency, float amplitude, float* out, size_t size) {
    RenderInternal<ADDITIVE>(frequency, amplitude, out, NULL, size);
  }

  void RenderQuadrature(
      float frequency, float amplitude, float* x, float* y, size_t size) {
    RenderInternal<QUADRATURE>(frequency, amplitude, x, y, size);
  }
  
 private:
  template<Mode mode>
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  void RenderInternal(
      float frequency, float amplitude, float* out, float* out_2, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Multiplying the capped frequency by four gives exactly one at
    // the cutoff. This also mutes the ramp target above the cutoff.
    frequency = FiniteMin(frequency, 0.25f);
    amplitude *= 1.0f - frequency * 4.0f;
#else
    if (frequency >= 0.25f) {
      frequency = 0.25f;
      amplitude = 0.0f;
    } else {
      amplitude *= 1.0f - frequency * 4.0f;
    }
#endif

    float x = x_;
    float y = y_;
    
    const float norm = x * x + y * y;
    if (__builtin_expect(norm <= 0.5f || norm >= 2.0f, 0)) {
      const float scale = stmlib::fast_rsqrt_carmack(norm);
      x *= scale;
      y *= scale;
    }
    
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Avoid a taken branch per frame on the normal block. Advance
    // each ramp one rounded addition at a time even after unrolling.
    constexpr size_t frames = mode == QUADRATURE ? 24 : 12;
    if (mode != NORMAL && size == frames) {
      float e = epsilon_;
      float vol = amplitude_;
      const float de = (Fast2Sin(frequency) - e) / float(frames);
      const float da = (amplitude - vol) / float(frames);
      // Two groups per quadrature block, one per additive block.
#pragma clang loop unroll_count(12)
      for (size_t i = 0; i < frames; ++i) {
#pragma clang fp reassociate(off)
        e += de;
        x += e * y;
        y -= e * x;
        vol += da;
        if (mode == ADDITIVE) {
          if (out) out[i] += vol * x;
        } else {
          out[i] = vol * x;
          out_2[i] = vol * y;
        }
      }
      x_ = x;
      y_ = y;
      epsilon_ = e;
      amplitude_ = vol;
      return;
    }
#endif

    stmlib::ParameterInterpolator epsilon(&epsilon_, Fast2Sin(frequency), size);
    stmlib::ParameterInterpolator am(&amplitude_, amplitude, size);
    while (size--) {
      const float e = epsilon.Next();
      x += e * y;
      y -= e * x;
      if (mode == ADDITIVE) {
        *out++ += am.Next() * x;
      } else if (mode == NORMAL) {
        *out++ = x;
      } else if (mode == QUADRATURE) {
        const float amplitude = am.Next();
        *out++ = x * amplitude;
        *out_2++ = y * amplitude;
      }
    }
    x_ = x;
    y_ = y;
  }
     
  // Oscillator state.
  float x_;
  float y_;

  // For interpolation of parameters.
  float epsilon_;
  float amplitude_;
  
  DISALLOW_COPY_AND_ASSIGN(FastSineOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_SINE_OSCILLATOR_H_
