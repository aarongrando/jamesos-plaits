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
//
// Harmonic oscillator based on Chebyshev polynomials: harmonics 1 to 24 for
// MAIN, and the eight harmonics of the organ for AUX.
//
// With t = 2 * sin(phase), harmonic k is T_k(t / 2). All banks share
//   u = t^2 - 2, v = u^2 - 2 and w = v^2 - 2,
// which are twice harmonics 2, 4 and 8. Harmonics 1 to 12 and the organ are
// short polynomials in these values. Harmonics 13 to 24 keep the recurrence
// between neighbors, from harmonics 12 and 13. There, harmonic k + 4 is
// v * harmonic(k) - harmonic(k - 4), which removes a third of the steps.
//
// These are exact identities. They are linear in the amplitudes, so linear
// ramps of the amplitudes are linear ramps of the coefficients.

#ifndef PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_

#include <stdint.h>

#include "stmlib/dsp/dsp.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#define HARMONIC_UNROLL _Pragma("clang loop unroll(full)")
#define HARMONIC_UNROLL_4 _Pragma("clang loop unroll_count(4)")
#define HARMONIC_KEEP(x) __asm__ volatile("" : "+r"(x))
#define HARMONIC_KEEP_HIGH(x) __asm__ volatile("" : "+W"(x))
#else
#define HARMONIC_UNROLL
#define HARMONIC_UNROLL_4
#define HARMONIC_KEEP(x)
#define HARMONIC_KEEP_HIGH(x)
#endif
#define HARMONIC_INLINE inline __attribute__((always_inline))

namespace plaits {

const int kNumMainHarmonics = 24;
const int kNumOrganHarmonics = 8;
const int kNumHarmonics = kNumMainHarmonics + kNumOrganHarmonics;

// The sums over the harmonics, for a few frames at a time. With a ramp, each
// coefficient is followed by its increment per frame.
template<bool ramp>
struct HarmonicSums {
  // The R3 registers hold three frames of a ramp, which then shares its
  // loads and stores. Two frames without a ramp need no spills.
  enum { kFrames = ramp ? 3 : 2 };

  struct Group {
    float value[kFrames];
  };

  enum Step {
    SET_PRODUCT,  // sum = c[i] * x
    ADD_PRODUCT,  // sum += c[i] * x
    ADD,          // sum += c[i]
    HORNER        // sum = sum * x + c[i]
  };

  // Finish each step in all frames before the next one. The R3 compiler
  // would otherwise interleave the steps, and spill the sums.
  static HARMONIC_INLINE void Keep(Group& sum) {
HARMONIC_UNROLL
    for (int j = 0; j < kFrames; ++j) {
      if (ramp) {
        // Leave the low registers to short loads and stores.
        HARMONIC_KEEP_HIGH(sum.value[j]);
      } else {
        HARMONIC_KEEP(sum.value[j]);
      }
    }
  }

  template<Step step>
  static HARMONIC_INLINE void Apply(
      Group& sum, const Group& x, float* c, int i) {
#pragma clang fp reassociate(off)
    if (ramp) i *= 2;
    float a = c[i];
    const float increment = ramp ? c[i + 1] : 0.0f;
#if defined(__PI32V2__)
    __asm__("" : "+w"(a));
#endif
HARMONIC_UNROLL
    for (int j = 0; j < kFrames; ++j) {
      if (ramp) a += increment;
      float& y = sum.value[j];
      if (step == SET_PRODUCT) y = a * x.value[j];
      if (step == ADD_PRODUCT) y += a * x.value[j];
      if (step == ADD) y += a;
      if (step == HORNER) y = y * x.value[j] + a;
    }
    if (ramp) c[i] = a;
    Keep(sum);
  }

  // sum = c[i] * x + c[i + 1], the two highest terms.
  static HARMONIC_INLINE void First(
      Group& sum, const Group& x, float* c, int i) {
    Apply<SET_PRODUCT>(sum, x, c, i);
    Apply<ADD>(sum, x, c, i + 1);
  }

  // total += sum * x
  static HARMONIC_INLINE void Accumulate(
      Group& total, const Group& sum, const Group& x) {
#pragma clang fp reassociate(off)
HARMONIC_UNROLL
    for (int j = 0; j < kFrames; ++j) {
      total.value[j] += sum.value[j] * x.value[j];
    }
    Keep(total);
  }

  // Harmonics 2, 4, 6, 8, 10 and 12, from the coefficients at i.
  static HARMONIC_INLINE void Even(
      Group& sum, const Group& u, const Group& v, const Group& w,
      float* c, int i) {
#pragma clang fp reassociate(off)
    First(sum, w, c, i);
HARMONIC_UNROLL
    for (int j = 0; j < kFrames; ++j) sum.value[j] *= v.value[j];
    Keep(sum);
    Apply<ADD_PRODUCT>(sum, w, c, i + 2);
    Group a;
    First(a, v, c, i + 3);
    Apply<HORNER>(a, v, c, i + 5);
    Accumulate(sum, a, u);
  }

  // Harmonics 1 to 12 of MAIN.
  static HARMONIC_INLINE void Low(
      Group& sum, const Group& t, const Group& u, const Group& v,
      const Group& w, float* c) {
    Even(sum, u, v, w, c, 0);
    Group odd, a;
    First(odd, v, c, 6);
    Apply<HORNER>(odd, v, c, 8);
    First(a, v, c, 9);
    Apply<HORNER>(a, v, c, 11);
    Accumulate(odd, a, u);
    Accumulate(sum, odd, t);
  }

  // Harmonics 13 to 24. The sum is harmonic(13) * b1 - harmonic(12) * b2.
  static HARMONIC_INLINE void High(
      Group& b1, Group& b2, const Group& t, const Group& v, float* c) {
#pragma clang fp reassociate(off)
    First(b1, v, c, 12);
HARMONIC_UNROLL
    for (int i = 1; i < 8; ++i) {
      Group b;
HARMONIC_UNROLL
      for (int j = 0; j < kFrames; ++j) {
        b.value[j] = t.value[j] * b1.value[j];
        if (i > 1) b.value[j] -= b2.value[j];
      }
      Keep(b);
      if (i < 4) {
        Apply<ADD_PRODUCT>(b, v, c, 12 + 2 * i);
        Apply<ADD>(b, v, c, 13 + 2 * i);
      } else {
        Apply<ADD>(b, v, c, 16 + i);
      }
      b2 = b1;
      b1 = b;
    }
  }

  static HARMONIC_INLINE void Organ(
      Group& sum, const Group& t, const Group& u, const Group& v,
      const Group& w, float* c) {
    Even(sum, u, v, w, c, 24);
    Group odd;
    First(odd, u, c, 30);
    Accumulate(sum, odd, t);
  }
};

class HarmonicOscillator {
 public:
  HarmonicOscillator() { }
  ~HarmonicOscillator() { }

  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    for (int i = 0; i < kNumHarmonics; ++i) {
      ramp_[2 * i] = 0.0f;
    }
  }

  // The amplitudes are those of harmonics 1 to 24, then 1, 2, 3, 4, 6, 8,
  // 10 and 12 for the organ. skip has the bits of ENGINE_SKIP_OUT and
  // ENGINE_SKIP_AUX. same_targets means that neither the frequency nor any
  // amplitude changed since the last call.
  HARMONIC_INLINE void Render(
      float frequency,
      const float* amplitudes,
      float* out,
      float* aux,
      size_t size,
      uint8_t skip,
      bool same_targets) {
    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }
    if (same_targets) {
      // The last ramp ended here. This also drops its rounding errors.
      RenderFrames<false>(target_, frequency, out, aux, size, skip);
      return;
    }
    SetTargets(frequency, amplitudes);
    const float step = 1.0f / static_cast<float>(size);
HARMONIC_UNROLL_4
    for (int i = 0; i < kNumHarmonics; ++i) {
      ramp_[2 * i + 1] = (target_[i] - ramp_[2 * i]) * step;
    }
    RenderFrames<true>(ramp_, frequency, out, aux, size, skip);
    // An output that is not rendered jumps to the end of its ramps.
    if (skip) {
      EndRamps(skip & ENGINE_SKIP_OUT ? 0 : kNumMainHarmonics,
               skip & ENGINE_SKIP_AUX ? kNumHarmonics : kNumMainHarmonics);
    }
  }

 private:
  void EndRamps(int first, int last) {
    for (int i = first; i < last; ++i) ramp_[2 * i] = target_[i];
  }

  // The coefficients of HarmonicSums::Even.
  static inline void SetEven(
      float* c, float a2, float a4, float a6, float a8, float a10,
      float a12) {
    c[0] = a12;
    c[1] = a4 - a12;
    c[2] = a8;
    c[3] = a10;
    c[4] = a6 - a10;
    c[5] = a2 - a6 - a10;
  }

  // Harmonics past Nyquist are silent.
  static inline float Clip(float attenuation, float frequency, int i) {
#if PLAITS_INTERNAL_SAMPLE_RATE == 48000 || PLAITS_INTERNAL_SAMPLE_RATE == 44100
    return FiniteMax(attenuation, 0.0f);
#else
    return frequency * static_cast<float>(i + 1) >= 0.5f
        ? 0.0f : attenuation;
#endif
  }

  __attribute__((noinline)) void SetTargets(
      float frequency, const float* amplitudes) {
    // Attenuate towards Nyquist. The polynomials in t, u, v and w take half
    // of the amplitudes.
    float a[kNumHarmonics];
    float attenuation[12];
    float x = 0.5f;
    float step = frequency;
#if PLAITS_INTERNAL_SAMPLE_RATE != 48000 && PLAITS_INTERNAL_SAMPLE_RATE != 44100
    // Keep the 48 kHz spectral tilt at the same physical frequency.
    step *= kSampleRate / 48000.0f;
#endif
HARMONIC_UNROLL_4
    for (int i = 0; i < 12; ++i) {
      x -= step;
      attenuation[i] = Clip(x, frequency, i);
      a[i] = amplitudes[i] * attenuation[i];
    }
    x += x;
    step += step;
HARMONIC_UNROLL_4
    for (int i = 12; i < kNumMainHarmonics; ++i) {
      x -= step;
      a[i] = amplitudes[i] * Clip(x, frequency, i);
    }
HARMONIC_UNROLL
    for (int i = 0; i < kNumOrganHarmonics; ++i) {
      a[24 + i] = amplitudes[24 + i] * attenuation[i < 4 ? i : 2 * i - 3];
    }

    float* c = target_;
    SetEven(c, a[1], a[3], a[5], a[7], a[9], a[11]);
    // The odd harmonics are t * (c[6..8] in v + u * (c[9..11] in v)).
    const float d = a[8] - a[10];
    const float e = a[4] - a[6];
    c[6] = d;
    c[7] = e + d;
    c[8] = a[0] - a[2] + e - d;
    c[9] = a[10];
    c[10] = a[6] - a[8];
    c[11] = a[2] - a[4] - a[10];
    // Harmonic k in 21 to 24 adds to v * harmonic(k - 4), and is taken from
    // harmonic(k - 8).
HARMONIC_UNROLL
    for (int i = 0; i < 4; ++i) {
      c[12 + 2 * i] = a[23 - i];
      c[13 + 2 * i] = a[19 - i];
      c[20 + i] = a[15 - i] - a[23 - i];
    }
    SetEven(c + 24, a[25], a[27], a[28], a[29], a[30], a[31]);
    c[30] = a[26];
    c[31] = a[24] - a[26];
  }

  template<bool ramp>
  HARMONIC_INLINE void RenderFrames(
      float* c, float frequency, float* out, float* aux, size_t size,
      uint8_t skip) {
#pragma clang fp reassociate(off)
    typedef HarmonicSums<ramp> Sums;
    typedef typename Sums::Group Group;
    const int kFrames = Sums::kFrames;
    const float kCycle = 4294967296.0f;
#if defined(__PI32V2__)
    // Low registers allow short loads and stores of the coefficients.
    __asm__("" : "+w"(c));
#endif
    float phase = phase_;
    float pitch = frequency_;
    const float step =
        (frequency * kCycle - pitch) / static_cast<float>(size);
    // Round each increment and each phase as separate frames would.
    const auto next_phase = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      pitch += step;
      phase += pitch;
      if (__builtin_expect(phase >= kCycle, 0)) phase -= kCycle;
    };
    int left = static_cast<int>(size);
    float tail[2][kFrames];
    float* end_out = nullptr;
    float* end_aux = nullptr;
    while (left > 0) {
#pragma clang fp reassociate(off)
      if (__builtin_expect(left < kFrames, 0)) {
        // Render a whole group for the last frames of an odd size.
        phase_ = phase;
        frequency_ = pitch;
        end_out = out;
        end_aux = aux;
        out = tail[0];
        aux = tail[1];
      }
      Group t, u, v, w;
      uint32_t word[kFrames];
HARMONIC_UNROLL
      for (int j = 0; j < kFrames; ++j) {
        next_phase();
        word[j] = PhaseWord(phase);
        t.value[j] = 2.0f * SinePhaseWord<true>(word[j]);
        u.value[j] = t.value[j] * t.value[j] - 2.0f;
        v.value[j] = u.value[j] * u.value[j] - 2.0f;
        w.value[j] = v.value[j] * v.value[j] - 2.0f;
        HARMONIC_KEEP(w.value[j]);
      }
      if (!(skip & ENGINE_SKIP_AUX)) {
        Group sum;
        Sums::Organ(sum, t, u, v, w, c);
HARMONIC_UNROLL
        for (int j = 0; j < kFrames; ++j) *aux++ = sum.value[j];
      }
      if (!(skip & ENGINE_SKIP_OUT)) {
        Group sum, b1, b2;
        Sums::Low(sum, t, u, v, w, c);
        Sums::High(b1, b2, t, v, c);
HARMONIC_UNROLL
        for (int j = 0; j < kFrames; ++j) {
          // Do not look up harmonics 12 and 13 before the sums on R3.
          uint32_t one = word[j];
          HARMONIC_KEEP(one);
          uint32_t twelve = one * 12;
          HARMONIC_KEEP(twelve);
          uint32_t thirteen = twelve + one;
          twelve += 0x40000000u;
          HARMONIC_KEEP(thirteen);
          HARMONIC_KEEP(twelve);
          sum.value[j] = sum.value[j] +
              SinePhaseWord<true>(thirteen) * b1.value[j] -
              SinePhaseWord<true>(twelve) * b2.value[j];
          HARMONIC_KEEP(sum.value[j]);
        }
HARMONIC_UNROLL
        for (int j = 0; j < kFrames; ++j) *out++ = sum.value[j];
      }
      left -= kFrames;
    }
    if (__builtin_expect(left < 0, 0)) {
      // Step to the actual end.
      phase = phase_;
      pitch = frequency_;
      for (int j = 0; j < left + kFrames; ++j) {
        next_phase();
        if (!(skip & ENGINE_SKIP_OUT)) end_out[j] = tail[0][j];
        if (!(skip & ENGINE_SKIP_AUX)) end_aux[j] = tail[1][j];
      }
      if (ramp) EndRamps(0, kNumHarmonics);
    }
    phase_ = phase;
    frequency_ = pitch;
  }

  static HARMONIC_INLINE uint32_t PhaseWord(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t word;
    __asm__("%0 = ftou(%1) (trunc)" : "=r"(word) : "r"(phase));
    return word;
#else
    // The dropped frames past an odd size can have a negative phase.
    return static_cast<uint32_t>(static_cast<int64_t>(phase));
#endif
  }

  // Oscillator state, in units of 2^-32 cycles. The scale only changes the
  // exponents: each sum rounds as it does in cycles.
  float phase_;
  float frequency_;

  // The coefficients at the end of the last ramp, and those it aimed at.
  // Interleave values and increments in one array for HarmonicSums.
  float ramp_[2 * kNumHarmonics];
  float target_[kNumHarmonics];

  DISALLOW_COPY_AND_ASSIGN(HarmonicOscillator);
};

}  // namespace plaits

#undef HARMONIC_UNROLL
#undef HARMONIC_UNROLL_4
#undef HARMONIC_KEEP
#undef HARMONIC_KEEP_HIGH
#undef HARMONIC_INLINE

#endif  // PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
