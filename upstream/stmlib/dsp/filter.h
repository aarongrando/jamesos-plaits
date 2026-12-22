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
// Zero-delay-feedback filters (one pole and SVF).
// Naive SVF.

#ifndef STMLIB_DSP_FILTER_H_
#define STMLIB_DSP_FILTER_H_

#include "stmlib/stmlib.h"
#include "stmlib/dsp/positive_reciprocal.h"

#include <cmath>
#include <algorithm>


namespace stmlib {

#if defined(FM1_PLAITS_VCF_RENDER_RAM) && \
    FM1_PLAITS_VCF_RENDER_RAM && defined(FM1_PLAITS_VCF_TU)
#define STMLIB_VCF_FILTER_INLINE __attribute__((always_inline)) inline
#else
#define STMLIB_VCF_FILTER_INLINE inline
#endif

enum FilterMode {
  FILTER_MODE_LOW_PASS,
  FILTER_MODE_BAND_PASS,
  FILTER_MODE_BAND_PASS_NORMALIZED,
  FILTER_MODE_HIGH_PASS
};

enum FrequencyApproximation {
  FREQUENCY_EXACT,
  FREQUENCY_ACCURATE,
  FREQUENCY_FAST,
  FREQUENCY_DIRTY
};

#define M_PI_F float(M_PI)
#define M_PI_POW_2 M_PI * M_PI
#define M_PI_POW_3 M_PI_POW_2 * M_PI
#define M_PI_POW_5 M_PI_POW_3 * M_PI_POW_2
#define M_PI_POW_7 M_PI_POW_5 * M_PI_POW_2
#define M_PI_POW_9 M_PI_POW_7 * M_PI_POW_2
#define M_PI_POW_11 M_PI_POW_9 * M_PI_POW_2

class DCBlocker {
 public:
  DCBlocker() { }
  ~DCBlocker() { }
  
  void Init(float pole) {
    x_ = 0.0f;
    y_ = 0.0f;
    pole_ = pole;
  }
  
  inline void Process(float* in_out, size_t size) {
    float x = x_;
    float y = y_;
    const float pole = pole_;
    while (size--) {
      float old_x = x;
      x = *in_out;
      *in_out++ = y = y * pole + x - old_x;
    }
    x_ = x;
    y_ = y;
  }
  
 private:
  float pole_;
  float x_;
  float y_;
};

class OnePole {
 public:
  OnePole() { }
  ~OnePole() { }
  
  void Init() {
    set_f<FREQUENCY_DIRTY>(0.01f);
    Reset();
  }
  
  void Reset() {
    state_ = 0.0f;
  }
  
  template<FrequencyApproximation approximation>
  static STMLIB_VCF_FILTER_INLINE float tan(float f) {
    if (approximation == FREQUENCY_EXACT) {
      // Clip coefficient to about 100.
      f = f < 0.497f ? f : 0.497f;
      return tanf(M_PI_F * f);
    } else if (approximation == FREQUENCY_DIRTY) {
      // Optimized for frequencies below 8kHz.
      const float a = 3.736e-01f * M_PI_POW_3;
      return f * (M_PI_F + a * f * f);
    } else if (approximation == FREQUENCY_FAST) {
      // The usual tangent approximation uses 3.1755e-01 and 2.033e-01, but
      // the coefficients used here are optimized to minimize error for the
      // 16Hz to 16kHz range, with a sample rate of 48kHz.
      const float a = 3.260e-01f * M_PI_POW_3;
      const float b = 1.823e-01f * M_PI_POW_5;
      float f2 = f * f;
      return f * (M_PI_F + f2 * (a + b * f2));
    } else if (approximation == FREQUENCY_ACCURATE) {
      // These coefficients don't need to be tweaked for the audio range.
      const float a = 3.333314036e-01f * M_PI_POW_3;
      const float b = 1.333923995e-01f * M_PI_POW_5;
      const float c = 5.33740603e-02f * M_PI_POW_7;
      const float d = 2.900525e-03f * M_PI_POW_9;
      const float e = 9.5168091e-03f * M_PI_POW_11;
      float f2 = f * f;
      return f * (M_PI_F + f2 * (a + f2 * (b + f2 * (c + f2 * (d + f2 * e)))));
    }
  }
  
  // Set frequency and resonance from true units. Various approximations
  // are available to avoid the cost of tanf.
  template<FrequencyApproximation approximation>
  inline void set_f(float f) {
    g_ = tan<approximation>(f);
    gi_ = PositiveReciprocal(1.0f + g_);
  }
  
  template<FilterMode mode>
  inline float Process(float in) {
    float lp;
    lp = (g_ * in + state_) * gi_;
    state_ = g_ * (in - lp) + lp;

    if (mode == FILTER_MODE_LOW_PASS) {
      return lp;
    } else if (mode == FILTER_MODE_HIGH_PASS) {
      return in - lp;
    } else {
      return 0.0f;
    }
  }
  
  template<FilterMode mode>
  inline void Process(float* in_out, size_t size) {
    while (size--) {
      *in_out = Process<mode>(*in_out);
      ++in_out;
    }
  }
  
 private:
  float g_;
  float gi_;
  float state_;
  
  DISALLOW_COPY_AND_ASSIGN(OnePole);
};




class Svf {
 public:
  Svf() : cached_approximation_tag_(0) { }
  ~Svf() { }
  
  void Init() {
    set_f_q<FREQUENCY_DIRTY>(0.01f, 100.0f);
    Reset();
  }
  
  void Reset() {
    state_1_ = state_2_ = 0.0f;
  }

  inline bool IsTinyState() const {
    return __builtin_fabsf(state_1_) < 1.0e-20f &&
        __builtin_fabsf(state_2_) < 1.0e-20f;
  }

  // Clear inaudible denormal-scale tails once at a block boundary. This avoids
  // modifying the floating-point control register or truncating audible state.
  inline void FlushTinyState() {
    if (__builtin_fabsf(state_1_) < 1.0e-20f) state_1_ = 0.0f;
    if (__builtin_fabsf(state_2_) < 1.0e-20f) state_2_ = 0.0f;
  }
  
  // Copy settings from another filter.
  inline void set(const Svf& f) {
    InvalidateCoefficientCache();
    g_ = f.g();
    r_ = f.r();
    h_ = f.h();
  }

  // Copy prepared coefficients and their cache key while retaining this
  // channel's independent SVF delay-line state.
  inline void CopyCoefficientsAndCacheFrom(const Svf& f) {
    g_ = f.g_;
    r_ = f.r_;
    h_ = f.h_;
    cached_f_bits_ = f.cached_f_bits_;
    cached_resonance_bits_ = f.cached_resonance_bits_;
    cached_approximation_tag_ = f.cached_approximation_tag_;
  }

  // Set all parameters from LUT.
  inline void set_g_r_h(float g, float r, float h) {
    InvalidateCoefficientCache();
    g_ = g;
    r_ = r;
    h_ = h;
  }
  
  // Set frequency and resonance coefficients from LUT, adjust remaining
  // parameter.
  inline void set_g_r(float g, float r) {
    InvalidateCoefficientCache();
    g_ = g;
    r_ = r;
    h_ = PositiveReciprocal(1.0f + r_ * g_ + g_ * g_);
  }

  // Set frequency from LUT, resonance in true units, adjust the rest.
  inline void set_g_q(float g, float resonance) {
    InvalidateCoefficientCache();
    g_ = g;
    r_ = PositiveReciprocal(resonance);
    h_ = PositiveReciprocal(1.0f + r_ * g_ + g_ * g_);
  }

  // Set frequency and resonance from true units. Various approximations
  // are available to avoid the cost of tanf.
  template<FrequencyApproximation approximation>
  STMLIB_VCF_FILTER_INLINE void set_f_q(float f, float resonance) {
    uint32_t f_bits;
    uint32_t resonance_bits;
    __builtin_memcpy(&f_bits, &f, sizeof(f_bits));
    __builtin_memcpy(&resonance_bits, &resonance, sizeof(resonance_bits));
    const uint8_t approximation_tag =
        static_cast<uint8_t>(approximation) + 1u;
    if (cached_approximation_tag_ == approximation_tag &&
        cached_f_bits_ == f_bits &&
        cached_resonance_bits_ == resonance_bits) {
      return;
    }
    g_ = OnePole::tan<approximation>(f);
    r_ = PositiveReciprocal(resonance);
    h_ = PositiveReciprocal(1.0f + r_ * g_ + g_ * g_);
    cached_f_bits_ = f_bits;
    cached_resonance_bits_ = resonance_bits;
    cached_approximation_tag_ = approximation_tag;
  }

  // Set the coefficients using the same math and key as set_f_q(), and report
  // whether this call recalculated them so a paired filter can copy settings.
  template<FrequencyApproximation approximation>
  STMLIB_VCF_FILTER_INLINE bool set_f_q_if_changed(float f, float resonance) {
    uint32_t f_bits;
    uint32_t resonance_bits;
    __builtin_memcpy(&f_bits, &f, sizeof(f_bits));
    __builtin_memcpy(&resonance_bits, &resonance, sizeof(resonance_bits));
    const uint8_t approximation_tag =
        static_cast<uint8_t>(approximation) + 1u;
    if (cached_approximation_tag_ == approximation_tag &&
        cached_f_bits_ == f_bits &&
        cached_resonance_bits_ == resonance_bits) {
      return false;
    }
    g_ = OnePole::tan<approximation>(f);
    r_ = 1.0f / resonance;
    h_ = 1.0f / (1.0f + r_ * g_ + g_ * g_);
    cached_f_bits_ = f_bits;
    cached_resonance_bits_ = resonance_bits;
    cached_approximation_tag_ = approximation_tag;
    return true;
  }

  // Set frequency and resonance without reusing the coefficient cache.
  // This is used by the analog bass drum, whose frequency changes per sample.
  template<FrequencyApproximation approximation>
  inline void set_f_q_uncached(float f, float resonance) {
    InvalidateCoefficientCache();
    g_ = OnePole::tan<approximation>(f);
    r_ = PositiveReciprocal(resonance);
    h_ = PositiveReciprocal(1.0f + r_ * g_ + g_ * g_);
  }

  template<FrequencyApproximation approximation>
  inline void set_f_q_uncached_two_step(float f, float resonance) {
    InvalidateCoefficientCache();
    g_ = OnePole::tan<approximation>(f);
    r_ = PositiveReciprocalTwoStep(resonance);
    h_ = PositiveReciprocalTwoStep(1.0f + r_ * g_ + g_ * g_);
  }
  
  template<FilterMode mode>
  STMLIB_VCF_FILTER_INLINE float Process(float in) {
    float hp, bp, lp;
    hp = (in - r_ * state_1_ - g_ * state_1_ - state_2_) * h_;
    bp = g_ * hp + state_1_;
    state_1_ = g_ * hp + bp;
    lp = g_ * bp + state_2_;
    state_2_ = g_ * bp + lp;
    
    if (mode == FILTER_MODE_LOW_PASS) {
      return lp;
    } else if (mode == FILTER_MODE_BAND_PASS) {
      return bp;
    } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
      return bp * r_;
    } else if (mode == FILTER_MODE_HIGH_PASS) {
      return hp;
    }
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep a snare mode in registers between calls to Next. The order
  // below matches the R3 band-pass recurrence, including both roundings
  // of the first integrator.
  struct BandPass {
    explicit BandPass(const Svf& f)
        : rg(f.r_ + f.g_), gh(f.g_ * f.h_), g2(f.g_ * 2.0f),
          s1(f.state_1_), s2(f.state_2_) { }
    inline float Next(float x) {
#pragma clang fp reassociate(off)
      return Integrate(gh * (x - (s2 + rg * s1)));
    }
    // With no input, the R3 path already negates the feedback sum.
    // Negate the invariant gain once and retain both integration roundings.
    inline float Ring() {
#pragma clang fp reassociate(off)
      return Integrate(-gh * (s2 + rg * s1));
    }
    inline float Integrate(float d) {
#pragma clang fp reassociate(off)
      const float bp = d + s1;
      s1 = bp + d;
      s2 += g2 * bp;
      return bp;
    }
    inline void Save(Svf& f) const {
      f.state_1_ = s1;
      f.state_2_ = s2;
    }
    const float rg, gh, g2;
    float s1, s2;
  };

  // The R3 gate uses the original low-pass order. Unlike BandPass,
  // its second integrator rounds once for lp and again for the state.
  // Keep both histories local until the end of the block.
  struct Gate {
    explicit Gate(const Svf& f)
        : g(f.g_), rg(f.r_ + f.g_), gh(f.g_ * f.h_),
          s1(f.state_1_), s2(f.state_2_) { }
    inline float Next(float x) {
#pragma clang fp reassociate(off)
      const float feedback = s2 + rg * s1;
      const float d = gh * (x - feedback);
      const float bp = d + s1;
      s1 = bp + d;
      const float t = bp * g;
      const float lp = t + s2;
      s2 = lp + t;
      return lp;
    }
    inline void Save(Svf& f) const {
      f.state_1_ = s1;
      f.state_2_ = s2;
    }
    const float g, rg, gh;
    float s1, s2;
  };

  // Band-pass mode with excitation leakage. Keep pi32v2's original
  // operation order while holding a single mode's state in registers.
  __attribute__((noinline)) void AccumulateBandPass(
      const float* __restrict in, float* __restrict out, size_t size,
      float gain, float leak) {
#pragma clang fp reassociate(off)
    BandPass bp(*this);
    // A null input indicates a settled pulse. Even muted modes must
    // continue to ring through tone changes.
    if (!in) {
      // Use one unrolled pass per six frames on the two native
      // block sizes. Keep the shorter excitation phase scalar.
      const auto ring = [&](size_t frames) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
        if (gain == 0.0f) {
          while (frames--) bp.Ring();
        } else {
          while (frames--) *out++ += gain * bp.Ring();
        }
      };
      for (; size >= 6; size -= 6) ring(6);
      if (__builtin_expect(size != 0, 0)) ring(size);
    } else if (gain == 0.0f) {
      while (size--) bp.Next(*in++);
    } else {
      while (size--) {
        const float x = *in++;
        *out++ += gain * (bp.Next(x) + x * leak);
      }
    }
    bp.Save(*this);
  }
#endif

  // The state after `n` (> 0) frames of silence. With I + N for one frame, the
  // state after n frames is (q I + p N) times the present one, and N * N is
  // trace * N - determinant * I, so doubling n takes two scalars.
  __attribute__((noinline)) void RingFor(uint32_t n) {
    const float gain = 2.0f * g_ * h_;
    const float damped = gain * (r_ + g_);
    const float trace = -(damped + g_ * gain);
    const float determinant = 2.0f * g_ * gain;
    float q = 1.0f;
    float p = 0.0f;
    for (uint32_t bit = 0x80000000u >> __builtin_clz(n); bit; bit >>= 1) {
      const float p2 = p * p;
      p = 2.0f * p * q + p2 * trace;
      q = q * q - p2 * determinant;
      if (n & bit) {
        const float last = p;
        p += q + last * trace;
        q -= last * determinant;
      }
    }
    const float s1 = state_1_;
    const float s2 = state_2_;
    state_1_ = q * s1 - p * (damped * s1 + gain * s2);
    state_2_ = q * s2 +
        p * (g_ * (2.0f - damped) * s1 - g_ * gain * s2);
  }

  // Algebraically equivalent band-pass TPT update with repeated terms
  // grouped for the Particle impulse filter. The caller supplies coefficient
  // combinations cached outside its sample loop. This changes floating-point
  // rounding slightly but preserves both integrator states and the full tail.
  STMLIB_VCF_FILTER_INLINE float ProcessBandPassReduced(
      float in, float r_plus_g, float two_g) {
    const float state_1 = state_1_;
    const float state_2 = state_2_;
    const float hp = (in - r_plus_g * state_1 - state_2) * h_;
    const float twice_ghp = two_g * hp;
    const float bp = 0.5f * twice_ghp + state_1;
    state_1_ = state_1 + twice_ghp;
    state_2_ = state_2 + two_g * bp;
    return bp;
  }
  
  template<FilterMode mode_1, FilterMode mode_2>
  STMLIB_VCF_FILTER_INLINE void Process(
      float in, float* out_1, float* out_2) {
    float hp, bp, lp;
    hp = (in - r_ * state_1_ - g_ * state_1_ - state_2_) * h_;
    bp = g_ * hp + state_1_;
    state_1_ = g_ * hp + bp;
    lp = g_ * bp + state_2_;
    state_2_ = g_ * bp + lp;
    
    if (mode_1 == FILTER_MODE_LOW_PASS) {
      *out_1 = lp;
    } else if (mode_1 == FILTER_MODE_BAND_PASS) {
      *out_1 = bp;
    } else if (mode_1 == FILTER_MODE_BAND_PASS_NORMALIZED) {
      *out_1 = bp * r_;
    } else if (mode_1 == FILTER_MODE_HIGH_PASS) {
      *out_1 = hp;
    }

    if (mode_2 == FILTER_MODE_LOW_PASS) {
      *out_2 = lp;
    } else if (mode_2 == FILTER_MODE_BAND_PASS) {
      *out_2 = bp;
    } else if (mode_2 == FILTER_MODE_BAND_PASS_NORMALIZED) {
      *out_2 = bp * r_;
    } else if (mode_2 == FILTER_MODE_HIGH_PASS) {
      *out_2 = hp;
    }
  }
  
  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
    
      float value;
      if (mode == FILTER_MODE_LOW_PASS) {
        value = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        value = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        value = bp * r_;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        value = hp;
      }
      
      *out = value;
      ++out;
      ++in;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  // Low-pass an excitation buffer and add the result to the auxiliary
  // signal. With no new excitation the previous contents are scratch.
  // If the last unforced step leaves both integrators bit-identical, the
  // output is constant until the next excitation or coefficient change.
  template<bool excited>
  inline bool ExciteLowPass(
      float* temp, float* aux, size_t size, float* constant = nullptr) {
    float s1 = state_1_, s2 = state_2_;
    const float g = g_, r = r_, h = h_;
    if (!size) return false;
    if (!excited && s1 == 0.0f && s2 == 0.0f) {
      for (size_t j = 0; j < size; ++j) temp[j] = 0.0f;
      if (constant) *constant = 0.0f;
      return true;
    }
    float lp, prev1, prev2;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(2)
#endif
    while (size--) {
      prev1 = s1;
      prev2 = s2;
      const float x = excited ? *temp : 0.0f;
      const float hp = (x - r * s1 - g * s1 - s2) * h;
      const float bp = g * hp + s1;
      s1 = g * hp + bp;
      lp = g * bp + s2;
      s2 = g * bp + lp;
      *temp++ = lp;
      *aux++ += lp;
    }
    state_1_ = s1;
    state_2_ = s2;
    auto bits = [](float f) {
      uint32_t word;
      __builtin_memcpy(&word, &f, sizeof(word));
      return word;
    };
    // Reserve a held zero for the silent branch above. A non-silent
    // state can emit a rounded zero and still add it to aux.
    if (excited || lp == 0.0f ||
        bits(s1) != bits(prev1) || bits(s2) != bits(prev2)) {
      return false;
    }
    if (constant) *constant = lp;
    return true;
  }

  // The arithmetic of Process(in, out, size), operation for operation, with
  // the three coefficients read once. In Process the compiler must assume a
  // store through out can change g_, r_ and h_ (all are floats) and reloads
  // them for every sample.
  template<FilterMode mode>
  inline void ProcessLocalCoefficients(
      const float* in, float* out, size_t size) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    const float g = g_;
    const float r = r_;
    const float h = h_;

    while (size--) {
      hp = (*in - r * state_1 - g * state_1 - state_2) * h;
      bp = g * hp + state_1;
      state_1 = g * hp + bp;
      lp = g * bp + state_2;
      state_2 = g * bp + lp;

      float value;
      if (mode == FILTER_MODE_LOW_PASS) {
        value = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        value = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        value = bp * r;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        value = hp;
      }

      *out = value;
      ++out;
      ++in;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }

  template<FilterMode mode>
  inline void ProcessAdd(const float* in, float* out, size_t size, float gain) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
    
      float value;
      if (mode == FILTER_MODE_LOW_PASS) {
        value = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        value = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        value = bp * r_;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        value = hp;
      }
      
      *out += gain * value;
      ++out;
      ++in;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size, size_t stride) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
    
      float value;
      if (mode == FILTER_MODE_LOW_PASS) {
        value = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        value = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        value = bp * r_;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        value = hp;
      }
      
      *out = value;
      out += stride;
      in += stride;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  inline void ProcessMultimode(
      const float* in,
      float* out,
      size_t size,
      float mode) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    float hp_gain = mode < 0.5f ? -mode * 2.0f : -2.0f + mode * 2.0f;
    float lp_gain = mode < 0.5f ? 1.0f - mode * 2.0f : 0.0f;
    float bp_gain = mode < 0.5f ? 0.0f : mode * 2.0f - 1.0f;
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
      *out = hp_gain * hp + bp_gain * bp + lp_gain * lp;
      ++in;
      ++out;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  inline void ProcessMultimodeLPtoHP(
      const float* in,
      float* out,
      size_t size,
      float mode) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    float hp_gain = std::min(-mode * 2.0f + 1.0f, 0.0f);
    float bp_gain = 1.0f - 2.0f * __builtin_fabsf(mode - 0.5f);
    float lp_gain = std::max(1.0f - mode * 2.0f, 0.0f);
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
      *out = hp_gain * hp + bp_gain * bp + lp_gain * lp;
      ++in;
      ++out;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  template<FilterMode mode>
  inline void Process(
      const float* in, float* out_1, float* out_2, size_t size,
      float gain_1, float gain_2) {
    float hp, bp, lp;
    float state_1 = state_1_;
    float state_2 = state_2_;
    
    while (size--) {
      hp = (*in - r_ * state_1 - g_ * state_1 - state_2) * h_;
      bp = g_ * hp + state_1;
      state_1 = g_ * hp + bp;
      lp = g_ * bp + state_2;
      state_2 = g_ * bp + lp;
    
      float value;
      if (mode == FILTER_MODE_LOW_PASS) {
        value = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        value = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        value = bp * r_;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        value = hp;
      }
      
      *out_1 += value * gain_1;
      *out_2 += value * gain_2;
      ++out_1;
      ++out_2;
      ++in;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }
  
  inline float g() const { return g_; }
  inline float r() const { return r_; }
  inline float h() const { return h_; }
  
 private:
  inline void InvalidateCoefficientCache() {
    cached_approximation_tag_ = 0;
  }

  float g_;
  float r_;
  float h_;

  float state_1_;
  float state_2_;
  uint32_t cached_f_bits_;
  uint32_t cached_resonance_bits_;
  uint32_t cached_approximation_tag_;
  
  DISALLOW_COPY_AND_ASSIGN(Svf);
};

static_assert(sizeof(Svf) == 32, "word cache tag must not grow Svf");
static_assert(alignof(Svf) == 4, "word cache tag requires existing word alignment");

// Naive Chamberlin SVF.
class NaiveSvf {
 public:
  NaiveSvf() { }
  ~NaiveSvf() { }
  
  void Init() {
    set_f_q<FREQUENCY_DIRTY>(0.01f, 100.0f);
    Reset();
  }
  
  void Reset() {
    lp_ = bp_ = 0.0f;
  }
  
  // Set frequency and resonance from true units. Various approximations
  // are available to avoid the cost of sinf.
  template<FrequencyApproximation approximation>
  inline void set_f_q(float f, float resonance) {
    if (approximation == FREQUENCY_EXACT) {
      f = f < 0.497f ? f : 0.497f;
      f_ = 2.0f * sinf(M_PI_F * f);
    } else {
      f = f < 0.158f ? f : 0.158f;
      f_ = 2.0f * M_PI_F * f;
    }
    damp_ = PositiveReciprocal(resonance);
  }
  
  template<FilterMode mode>
  inline float Process(float in) {
    float hp, notch, bp_normalized;
    bp_normalized = bp_ * damp_;
    notch = in - bp_normalized;
    lp_ += f_ * bp_;
    hp = notch - lp_;
    bp_ += f_ * hp;
    
    if (mode == FILTER_MODE_LOW_PASS) {
      return lp_;
    } else if (mode == FILTER_MODE_BAND_PASS) {
      return bp_;
    } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
      return bp_normalized;
    } else if (mode == FILTER_MODE_HIGH_PASS) {
      return hp;
    }
  }
  
  inline float lp() const { return lp_; }
  inline float bp() const { return bp_; }
  
  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size) {
    float hp, notch, bp_normalized;
    float lp = lp_;
    float bp = bp_;
    while (size--) {
      bp_normalized = bp * damp_;
      notch = *in++ - bp_normalized;
      lp += f_ * bp;
      hp = notch - lp;
      bp += f_ * hp;
      
      if (mode == FILTER_MODE_LOW_PASS) {
        *out++ = lp;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        *out++ = bp;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        *out++ = bp_normalized;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        *out++ = hp;
      }
    }
    lp_ = lp;
    bp_ = bp;
  }
  
  inline void Split(const float* in, float* low, float* high, size_t size) {
    float hp, notch, bp_normalized;
    float lp = lp_;
    float bp = bp_;
    while (size--) {
      bp_normalized = bp * damp_;
      notch = *in++ - bp_normalized;
      lp += f_ * bp;
      hp = notch - lp;
      bp += f_ * hp;
      *low++ = lp;
      *high++ = hp;
    }
    lp_ = lp;
    bp_ = bp;
  }

  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size, size_t decimate) {
    float hp, notch, bp_normalized;
    float lp = lp_;
    float bp = bp_;
    size_t n = decimate - 1;
    while (size--) {
      bp_normalized = bp * damp_;
      notch = *in++ - bp_normalized;
      lp += f_ * bp;
      hp = notch - lp;
      bp += f_ * hp;
      
      ++n;
      if (n == decimate) {
        if (mode == FILTER_MODE_LOW_PASS) {
          *out++ = lp;
        } else if (mode == FILTER_MODE_BAND_PASS) {
          *out++ = bp;
        } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
          *out++ = bp_normalized;
        } else if (mode == FILTER_MODE_HIGH_PASS) {
          *out++ = hp;
        }
        n = 0;
      }
    }
    lp_ = lp;
    bp_ = bp;
  }
  
 private:
  float f_;
  float damp_;
  float lp_;
  float bp_;
  
  DISALLOW_COPY_AND_ASSIGN(NaiveSvf);
};



// Modified Chamberlin SVF (Duane K. Wise) 
// http://www.dafx.ca/proceedings/papers/p_053.pdf
class ModifiedSvf {
 public:
  ModifiedSvf() { }
  ~ModifiedSvf() { }
  
  void Init() {
    Reset();
  }
  
  void Reset() {
    lp_ = bp_ = 0.0f;
  }
  
  inline void set_f_fq(float f, float fq) {
    f_ = f;
    fq_ = fq;
    x_ = 0.0f;
  }
  
  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size) {
    float lp = lp_;
    float bp = bp_;
    float x = x_;
    const float fq = fq_;
    const float f = f_;
    while (size--) {
      lp += f * bp;
      bp += -fq * bp -f * lp + *in;
      if (mode == FILTER_MODE_BAND_PASS ||
          mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        bp += x;
      }
      x = *in++;
      
      if (mode == FILTER_MODE_LOW_PASS) {
        *out++ = lp * f;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        *out++ = bp * f;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        *out++ = bp * fq;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        *out++ = x - lp * f - bp * fq;
      }
    }
    lp_ = lp;
    bp_ = bp;
    x_ = x;
  }
  
 private:
  float f_;
  float fq_;
  float x_;
  float lp_;
  float bp_;
  
  DISALLOW_COPY_AND_ASSIGN(ModifiedSvf);
};



// Two passes of modified Chamberlin SVF with the same coefficients -
// to implement Linkwitz–Riley (Butterworth squared) crossover filters.
class CrossoverSvf {
 public:
  CrossoverSvf() { }
  ~CrossoverSvf() { }
  
  void Init() {
    Reset();
  }
  
  void Reset() {
    lp_[0] = bp_[0] = lp_[1] = bp_[1] = 0.0f;
    x_[0] = 0.0f;
    x_[1] = 0.0f;
  }
  
  inline void set_f_fq(float f, float fq) {
    f_ = f;
    fq_ = fq;
  }
  
  template<FilterMode mode>
  inline void Process(const float* in, float* out, size_t size) {
    float lp_1 = lp_[0];
    float bp_1 = bp_[0];
    float lp_2 = lp_[1];
    float bp_2 = bp_[1];
    float x_1 = x_[0];
    float x_2 = x_[1];
    const float fq = fq_;
    const float f = f_;
    while (size--) {
      lp_1 += f * bp_1;
      bp_1 += -fq * bp_1 -f * lp_1 + *in;
      if (mode == FILTER_MODE_BAND_PASS ||
          mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        bp_1 += x_1;
      }
      x_1 = *in++;
      
      float y;
      if (mode == FILTER_MODE_LOW_PASS) {
        y = lp_1 * f;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        y = bp_1 * f;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        y = bp_1 * fq;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        y = x_1 - lp_1 * f - bp_1 * fq;
      }
      
      lp_2 += f * bp_2;
      bp_2 += -fq * bp_2 -f * lp_2 + y;
      if (mode == FILTER_MODE_BAND_PASS ||
          mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        bp_2 += x_2;
      }
      x_2 = y;
      
      if (mode == FILTER_MODE_LOW_PASS) {
        *out++ = lp_2 * f;
      } else if (mode == FILTER_MODE_BAND_PASS) {
        *out++ = bp_2 * f;
      } else if (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
        *out++ = bp_2 * fq;
      } else if (mode == FILTER_MODE_HIGH_PASS) {
        *out++ = x_2 - lp_2 * f - bp_2 * fq;
      }
    }
    lp_[0] = lp_1;
    bp_[0] = bp_1;
    lp_[1] = lp_2;
    bp_[1] = bp_2;
    x_[0] = x_1;
    x_[1] = x_2;
  }
  
 private:
  float f_;
  float fq_;
  float x_[2];
  float lp_[2];
  float bp_[2];
  
  DISALLOW_COPY_AND_ASSIGN(CrossoverSvf);
};

}  // namespace stmlib

#undef STMLIB_VCF_FILTER_INLINE

#endif  // STMLIB_DSP_FILTER_H_
