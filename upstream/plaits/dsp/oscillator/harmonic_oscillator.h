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
// Harmonic oscillator based on Chebyshev polynomials.
// Works well for a small number of harmonics. For the higher order harmonics,
// we need to reinitialize the recurrence by computing two high harmonics.

#ifndef PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_




#ifndef FM1_HARMONIC_TEMPORAL_BLOCK_SIZE
#define FM1_HARMONIC_TEMPORAL_BLOCK_SIZE 12
#endif

#ifndef FM1_HARMONIC_TEMPORAL_RAM
#define FM1_HARMONIC_TEMPORAL_RAM 1
#endif

#ifndef FM1_HARMONIC_TRIPLE_RAM
#define FM1_HARMONIC_TRIPLE_RAM 0
#endif
#if FM1_HARMONIC_TRIPLE_RAM != 0 && FM1_HARMONIC_TRIPLE_RAM != 1
#error "FM1_HARMONIC_TRIPLE_RAM must be 0 or 1"
#endif

/* Keep Temporal math selection independent from executable-bank placement.
 * When the larger Triple kernel is selected for RAM, Temporal stays on XIP. */
#if FM1_HARMONIC_TEMPORAL_RAM && !FM1_HARMONIC_TRIPLE_RAM
#define FM1_HARMONIC_TEMPORAL_RAM_PLACEMENT 1
#else
#define FM1_HARMONIC_TEMPORAL_RAM_PLACEMENT 0
#endif


#ifndef FM1_HARMONIC_CLENSHAW
#define FM1_HARMONIC_CLENSHAW 1
#endif
#if 1 != 0 && \
    1 != 1
#error "FM1_HARMONIC_CLENSHAW_SHARED_STEP must be 0 or 1"
#endif
#if 1 != 0 && \
    1 != 1
#error "FM1_HARMONIC_CLENSHAW_SHARED_STEP_KEEP_FREQ_DIV must be 0 or 1"
#endif
#ifndef FM1_HARMONIC_STABLE_AMPLITUDE_EPSILON
#define FM1_HARMONIC_STABLE_AMPLITUDE_EPSILON 1.0e-7f
#endif
#ifndef FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON
#define FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON 1.0e-6f
#endif
#if 1 && \
    !1
#error "Settled amplitude path requires stable amplitude fastpath"
#endif
#if 1 && \
    (!FM1_HARMONIC_CLENSHAW || !1)
#error "Stable amplitude fastpath requires separate-bank Clenshaw"
#endif

#if FM1_HARMONIC_TEMPORAL_RAM_PLACEMENT && defined(FM1_DEVICE)
#define FM1_HARMONIC_TEMPORAL_RAM_CODE \
  __attribute__((section(".ram_audio.harmonic")))
#else
#define FM1_HARMONIC_TEMPORAL_RAM_CODE
#endif

#if FM1_HARMONIC_TRIPLE_RAM && defined(FM1_DEVICE)
#define FM1_HARMONIC_TRIPLE_RAM_CODE \
  __attribute__((section(".ram_audio.harmonic"), noinline, used))
#else
#define FM1_HARMONIC_TRIPLE_RAM_CODE
#endif

#if 1 && \
    FM1_HARMONIC_TEMPORAL_BLOCK_SIZE != 12 && \
    FM1_HARMONIC_TEMPORAL_BLOCK_SIZE != 24
#error "Temporal harmonic recurrence supports 12- or 24-frame blocks"
#endif

#include <stdint.h>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

#if defined(FM1_HARMONIC_RAM_TU) || defined(FM1_HARMONIC_TRIPLE_RAM_TU)
__attribute__((always_inline))
#endif
inline float HarmonicAmplitudeAttenuation(float normalized_frequency) {
  // At 48 kHz and at the 44.1 kHz reference rate this is the official
  // expression (callers clip normalized_frequency at 0.5).
#if PLAITS_INTERNAL_SAMPLE_RATE == 48000 || PLAITS_INTERNAL_SAMPLE_RATE == 44100
  return 1.0f - normalized_frequency * 2.0f;
#else
  // Keep the 48 kHz spectral tilt at the same physical frequency while still
  // hard-clipping partial oscillators at the current source Nyquist.
  if (normalized_frequency >= 0.5f) {
    return 0.0f;
  }
  return 1.0f - (normalized_frequency * 2.0f) *
      (kSampleRate / 48000.0f);
#endif
}

template<int num_harmonics>
class HarmonicOscillator {
 public:
  HarmonicOscillator() { }
  ~HarmonicOscillator() { }

  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    stable_target_valid_ = false;
    stable_amplitude_settled_ = false;
    for (int i = 0; i < num_harmonics; ++i) {
      amplitude_[i] = 0.0f;
    }
  }
  
  template<int first_harmonic_index>
#if FM1_HARMONIC_CLENSHAW && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((minsize))
#endif
  void Render(
      float frequency,
      const float* amplitudes,
      float* out,
      size_t size) {
    stable_target_valid_ = false;
    stable_amplitude_settled_ = false;
#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
    if (first_harmonic_index != 1) {
#if FM1_HARMONIC_TEMPORAL_RAM_PLACEMENT && defined(FM1_DEVICE)
      typedef bool (HarmonicOscillator<num_harmonics>::*TemporalRenderer)(
          float, const float*, float*, size_t);
      TemporalRenderer volatile temporal_renderer =
          &HarmonicOscillator<num_harmonics>::template
              RenderTemporal<first_harmonic_index>;
      if ((this->*temporal_renderer)(frequency, amplitudes, out, size)) {
        return;
      }
#else
      if (RenderTemporal<first_harmonic_index>(frequency, amplitudes, out, size)) {
        return;
      }
#endif
    }
#else
    if (RenderTemporal<first_harmonic_index>(frequency, amplitudes, out, size)) {
      return;
    }
#endif

    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }
    
    stmlib::ParameterInterpolator am[num_harmonics];
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    
    for (int i = 0; i < num_harmonics; ++i) {
      float f = frequency * static_cast<float>(first_harmonic_index + i);
      if (f >= 0.5f) {
        f = 0.5f;
      }
      am[i].Init(
          &amplitude_[i], amplitudes[i] * HarmonicAmplitudeAttenuation(f), size);
    }

    while (size--) {
      phase_ += fm.Next();
      if (phase_ >= 1.0f) {
        phase_ -= 1.0f;
      }
      const float two_x = 2.0f * SineNoWrap(phase_);
      float previous, current;
      if (first_harmonic_index == 1) {
        previous = 1.0f;
        current = two_x * 0.5f;
      } else {
        const float k = first_harmonic_index;
        previous = Sine(phase_ * (k - 1.0f) + 0.25f);
        current = Sine(phase_ * k);
      }
      
      float sum = 0.0f;
      for (int i = 0; i < num_harmonics; ++i) {
        sum += am[i].Next() * current;
        float temp = current;
        current = two_x * current - previous;
        previous = temp;
      }
      if (first_harmonic_index == 1) {
        *out++ = sum;
      } else {
        *out++ += sum;
      }
    }
  }

  bool HasSamePhaseAndFrequency(
      const HarmonicOscillator<num_harmonics>& other) const {
    return SameBits(phase_, other.phase_) &&
        SameBits(frequency_, other.frequency_);
  }

  // Render two same-frequency banks while sharing the sine lookup and
  // Chebyshev recurrence. If state diverged, return without touching either
  // oscillator or output so the caller can use the original render order.
  template<int first_harmonic_index>
#if FM1_HARMONIC_CLENSHAW && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((minsize))
#endif
  bool RenderPair(
      HarmonicOscillator<num_harmonics>& other,
      float frequency,
      const float* amplitudes,
      float* out,
      const float* other_amplitudes,
      float* other_out,
      size_t size) {
    stable_target_valid_ = false;
    other.stable_target_valid_ = false;
    stable_amplitude_settled_ = false;
    other.stable_amplitude_settled_ = false;
    if (out == other_out ||
        !SameBits(phase_, other.phase_) ||
        !SameBits(frequency_, other.frequency_)) {
      return false;
    }

    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }

    {
      struct PairedAmplitudeIncrement {
        float value;
        float other_value;
      } increment[num_harmonics];
      stmlib::ParameterInterpolator fm(&frequency_, frequency, size);

      for (int i = 0; i < num_harmonics; ++i) {
        float f = frequency * static_cast<float>(first_harmonic_index + i);
        if (f >= 0.5f) {
          f = 0.5f;
        }
        const float attenuation = HarmonicAmplitudeAttenuation(f);
        increment[i].value =
            (amplitudes[i] * attenuation - amplitude_[i]) /
            static_cast<float>(size);
        increment[i].other_value =
            (other_amplitudes[i] * attenuation - other.amplitude_[i]) /
            static_cast<float>(size);
      }

      while (size--) {
        phase_ += fm.Next();
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
        }
        const float two_x = 2.0f * SineNoWrap(phase_);
        float previous, current;
        if (first_harmonic_index == 1) {
          previous = 1.0f;
          current = two_x * 0.5f;
        } else {
          const float k = first_harmonic_index;
          previous = Sine(phase_ * (k - 1.0f) + 0.25f);
          current = Sine(phase_ * k);
        }

        float sum = 0.0f;
        float other_sum = 0.0f;
        for (int i = 0; i < num_harmonics; ++i) {
          amplitude_[i] += increment[i].value;
          sum += amplitude_[i] * current;
          other.amplitude_[i] += increment[i].other_value;
          other_sum += other.amplitude_[i] * current;
          const float temp = current;
          current = two_x * current - previous;
          previous = temp;
        }
        if (first_harmonic_index == 1) {
          *out++ = sum;
          *other_out++ = other_sum;
        } else {
          *out++ += sum;
          *other_out++ += other_sum;
        }
      }
    }

    other.phase_ = phase_;
    other.frequency_ = frequency_;
    return true;
  }
 private:
  // The organ uses partials 0, 1, 2, 3, 5, 7, 9 and 11. Only its
  // temporary ramp steps are packed. Other masks keep their full rows.
  template<uint32_t mask>
  static constexpr bool CompactOrgan() {
    return num_harmonics == 12 && mask == 0xaafu;
  }

  template<uint32_t mask>
  static inline int RampIndex(int i) {
    return !CompactOrgan<mask>() || i < 4 ? i : (i >> 1) + 2;
  }

 public:
  // Render the 1..N bank, its 1..N companion and the following N..2N bank
  // together. Share the base sine and phase increment, while retaining direct
  // high-bank seeds so the recurrence stays bit-identical to separate renders.
  // If oscillator state is not aligned, leave it untouched for fallback.
  template<int first_harmonic_index, uint32_t companion_mask = ~0u>
  FM1_HARMONIC_TRIPLE_RAM_CODE
  bool RenderTriple(
      HarmonicOscillator<num_harmonics>& high,
      HarmonicOscillator<num_harmonics>& companion,
      float frequency,
      const float* amplitudes,
      float* out,
      const float* high_amplitudes,
      const float* companion_amplitudes,
      float* companion_out,
      size_t size,
      // Outputs the caller does not read: bit 0 (value 1) = out, bit 1
      // (value 2) = companion_out; the same values as ENGINE_SKIP_OUT/AUX.
      uint8_t skip = 0,
      bool same_targets = false) {
    if (out == companion_out || size == 0 ||
        !SameBits(phase_, high.phase_) ||
        !SameBits(phase_, companion.phase_) ||
        !SameBits(frequency_, high.frequency_) ||
        !SameBits(frequency_, companion.frequency_)) {
      return false;
    }

    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }

    {
#if FM1_HARMONIC_CLENSHAW
      // Evaluate the contiguous 24-term MAIN series and 12-term AUX series
      // with Clenshaw's recurrence. This path is used only after the three
      // oscillators' phase and frequency states have been proven bit-aligned
      // above. It advances every amplitude state exactly once per sample and
      // retains all coefficients and their original interpolation.
      if (first_harmonic_index != 1) {
        return false;
      }
      // One contiguous row per bank for the three-frame recurrence below.
      struct TripleAmplitudeIncrement {
        float low[num_harmonics];
        float high[num_harmonics];
        float companion[CompactOrgan<companion_mask>() ? 8 : num_harmonics];

        inline void SetCompanion(int i, float value) {
          if (!CompactOrgan<companion_mask>() || ((companion_mask >> i) & 1u)) {
            companion[RampIndex<companion_mask>(i)] = value;
          }
        }

        inline float GetCompanion(int i) const {
          return !CompactOrgan<companion_mask>() || ((companion_mask >> i) & 1u)
              ? companion[RampIndex<companion_mask>(i)] : 0.0f;
        }
      } increment;
      bool stable_amplitudes = false;
      bool cached_targets_match = stable_target_valid_ &&
          high.stable_target_valid_ && companion.stable_target_valid_;
      const float interpolation_step = 1.0f / static_cast<float>(size);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Round each pitch increment even when the phase loop is unrolled.
      float pitch = frequency_;
      const float step = (frequency - pitch) / static_cast<float>(size);
      const auto next_frequency = [&]() {
#pragma clang fp reassociate(off)
        pitch += step;
        return pitch;
      };
#else
      stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
      const auto next_frequency = [&]() { return fm.Next(); };
#endif

      for (int i = 0; cached_targets_match && !same_targets &&
           i < num_harmonics; ++i) {
        float low_f = frequency * static_cast<float>(first_harmonic_index + i);
        if (low_f >= 0.5f) {
          low_f = 0.5f;
        }
        float high_f = frequency * static_cast<float>(
            first_harmonic_index + num_harmonics + i);
        if (high_f >= 0.5f) {
          high_f = 0.5f;
        }
        const float low_attenuation = HarmonicAmplitudeAttenuation(low_f);
        const float high_attenuation = HarmonicAmplitudeAttenuation(high_f);
        const float low_target = amplitudes[i] * low_attenuation;
        const float high_target = high_amplitudes[i] * high_attenuation;
        const float companion_target =
            companion_amplitudes[i] * low_attenuation;
        if (!SameBits(stable_target_[i], low_target) ||
            !SameBits(high.stable_target_[i], high_target) ||
            !SameBits(companion.stable_target_[i], companion_target)) {
          cached_targets_match = false;
          break;  // The slow path recomputes every target.
        }
      }

      // Changed targets always need one interpolation block. Keep this
      // loop independent of the settle checks and their cached-target reads.
      if (!cached_targets_match) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    (PLAITS_INTERNAL_SAMPLE_RATE == 44100 || PLAITS_INTERNAL_SAMPLE_RATE == 48000)
        // At these rates clipping the frequency at 0.5 gives the same
        // attenuation as clamping 1 - 2f at zero. Prepare all three banks
        // together so the lower pair shares each attenuation. The absent
        // organ partials start at zero and never receive a nonzero target.
#pragma clang loop unroll(full)
        for (int i = 0; i < num_harmonics; ++i) {
          const float low_f = frequency *
              static_cast<float>(first_harmonic_index + i);
          const float low_attenuation = FiniteMax(1.0f - 2.0f * low_f, 0.0f);
          if (i >= 32 || ((companion_mask >> i) & 1u)) {
            const float companion_target =
                companion_amplitudes[i] * low_attenuation;
            increment.SetCompanion(i,
                (companion_target - companion.amplitude_[i]) * interpolation_step);
            companion.stable_target_[i] = companion_target;
          } else {
            increment.SetCompanion(i, 0.0f);
            companion.stable_target_[i] = 0.0f;
          }
          const float low_target = amplitudes[i] * low_attenuation;
          increment.low[i] =
              (low_target - amplitude_[i]) * interpolation_step;
          stable_target_[i] = low_target;
          const float high_f = frequency * static_cast<float>(
              first_harmonic_index + num_harmonics + i);
          const float high_attenuation = FiniteMax(1.0f - 2.0f * high_f, 0.0f);
          const float high_target = high_amplitudes[i] * high_attenuation;
          increment.high[i] =
              (high_target - high.amplitude_[i]) * interpolation_step;
          high.stable_target_[i] = high_target;
        }
#else
        // When the highest partial is below Nyquist the entire bank
        // can skip the individual frequency clamps.
        // The lower and organ banks share attenuation. A separate upper
        // pass keeps their pointers in registers on R3.
        const auto prepare = [&](bool clip) __attribute__((always_inline)) {
          for (int i = 0; i < num_harmonics; ++i) {
            float low_f = frequency *
                static_cast<float>(first_harmonic_index + i);
            if (clip && low_f >= 0.5f) low_f = 0.5f;
            const float low_attenuation = HarmonicAmplitudeAttenuation(low_f);
            const float low_target = amplitudes[i] * low_attenuation;
            const float companion_target =
                companion_amplitudes[i] * low_attenuation;
            increment.low[i] =
                (low_target - amplitude_[i]) * interpolation_step;
            increment.SetCompanion(i,
                (companion_target - companion.amplitude_[i]) * interpolation_step);
            stable_target_[i] = low_target;
            companion.stable_target_[i] = companion_target;
          }
          for (int i = 0; i < num_harmonics; ++i) {
            float high_f = frequency * static_cast<float>(
                first_harmonic_index + num_harmonics + i);
            if (clip && high_f >= 0.5f) high_f = 0.5f;
            const float high_attenuation = HarmonicAmplitudeAttenuation(high_f);
            const float high_target = high_amplitudes[i] * high_attenuation;
            increment.high[i] =
                (high_target - high.amplitude_[i]) * interpolation_step;
            high.stable_target_[i] = high_target;
          }
        };
        if (frequency * static_cast<float>(first_harmonic_index +
                2 * num_harmonics - 1) < 0.5f) {
          prepare(false);
        } else {
          prepare(true);
        }
#endif
        stable_amplitude_settled_ = false;
        high.stable_amplitude_settled_ = false;
        companion.stable_amplitude_settled_ = false;
      } else if (stable_amplitude_settled_ &&
          high.stable_amplitude_settled_ &&
          companion.stable_amplitude_settled_ &&
          FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON > 0.0f &&
          FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON <= 1.0e-3f) {
        // No error tests, target-cache writes, or increments on stable blocks.
        stable_amplitudes = true;
      } else {
        // The three targets matched bit for bit. Reuse their cached values.
        bool within_settle_bound =
            FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON > 0.0f &&
            FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON <= 1.0e-3f;
        for (int i = 0; i < num_harmonics; ++i) {
          const float low_target = stable_target_[i];
          const float high_target = high.stable_target_[i];
          const float companion_target = companion.stable_target_[i];
          const float low_error = low_target - amplitude_[i];
          const float high_error = high_target - high.amplitude_[i];
          const float companion_error =
              companion_target - companion.amplitude_[i];
          const float low_magnitude = low_target < 0.0f ?
              -low_target : low_target;
          const float high_magnitude = high_target < 0.0f ?
              -high_target : high_target;
          const float companion_magnitude = companion_target < 0.0f ?
              -companion_target : companion_target;
          const float low_bound = FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON *
              (low_magnitude > 1.0f ? low_magnitude : 1.0f);
          const float high_bound = FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON *
              (high_magnitude > 1.0f ? high_magnitude : 1.0f);
          const float companion_bound =
              FM1_HARMONIC_SETTLED_AMPLITUDE_EPSILON *
              (companion_magnitude > 1.0f ? companion_magnitude : 1.0f);
          if (within_settle_bound &&
              (!(low_magnitude <= 3.0e38f) ||
              !(high_magnitude <= 3.0e38f) ||
              !(companion_magnitude <= 3.0e38f) ||
              !(low_error >= -low_bound && low_error <= low_bound) ||
              !(high_error >= -high_bound && high_error <= high_bound) ||
              !(companion_error >= -companion_bound &&
                companion_error <= companion_bound))) {
            within_settle_bound = false;
          }
          increment.low[i] =
              (low_target - amplitude_[i]) * interpolation_step;
          increment.high[i] =
              (high_target - high.amplitude_[i]) * interpolation_step;
          increment.SetCompanion(i,
              (companion_target - companion.amplitude_[i]) * interpolation_step);
        }
        stable_amplitudes = within_settle_bound;
        if (stable_amplitudes) {
          for (int i = 0; i < num_harmonics; ++i) {
            amplitude_[i] = stable_target_[i];
            high.amplitude_[i] = high.stable_target_[i];
            companion.amplitude_[i] = companion.stable_target_[i];
          }
        }
        stable_amplitude_settled_ = stable_amplitudes;
        high.stable_amplitude_settled_ = stable_amplitudes;
        companion.stable_amplitude_settled_ = stable_amplitudes;
      }
      stable_target_valid_ = true;
      high.stable_target_valid_ = true;
      companion.stable_target_valid_ = true;

      // Keep low MAIN, upper MAIN, and AUX as independent 12-term chains.
      // The upper-bank final form uses its original T_12/T_13 seeds; this
      // limits recurrence dependency depth while retaining all partials.
      if (skip) {
        // One output is not read. Its chains are left out of the sample
        // loop; the chains that are read use the statements of the full
        // loops below unchanged. All three banks still share one phase, and
        // a bank that is not rendered jumps to the end of its amplitude ramp.
        const bool main = !(skip & 1);
        if (!stable_amplitudes) {
          const float steps = static_cast<float>(size);
          for (int i = 0; i < num_harmonics; ++i) {
            if (main) {
              // The same absent partials as in WalkFrames stay zero.
              if (i >= 32 || ((companion_mask >> i) & 1u)) {
                companion.amplitude_[i] += increment.GetCompanion(i) * steps;
              }
            } else {
              amplitude_[i] += increment.low[i] * steps;
              high.amplitude_[i] += increment.high[i] * steps;
            }
          }
        }
      }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      if (!(skip & 1)) {
        // Three frames share each coefficient and increment while keeping
        // the Clenshaw states and arguments in the R3 register file.
        float phase = phase_;
        // Keep separate base registers for both neighbors, so both
        // lookups use scaled indexed loads in each of the three frames.
        const auto sample = [](float phase) __attribute__((always_inline)) {
          const float cell = phase * kSineLUTSize;
          MAKE_INTEGRAL_FRACTIONAL(cell);
          const int index = cell_integral & ((1 << kSineLUTBits) - 1);
          const float* second = lut_sine + 1;
          __asm__("" : "+r"(second));
          const float a = lut_sine[index];
          return a + (second[index] - a) * cell_fractional;
        };
        while (size >= 3) {
          float x[3], previous[3], current[3];
#pragma clang loop unroll(full)
          for (int j = 0; j < 3; ++j) {
            phase += next_frequency();
            if (__builtin_expect(phase >= 1.0f, 0)) {
              phase -= 1.0f;
            }
            x[j] = sample(phase);
            previous[j] = sample(phase * static_cast<float>(
                first_harmonic_index + num_harmonics - 1) + 0.25f);
            current[j] = sample(phase * static_cast<float>(
                first_harmonic_index + num_harmonics));
          }
          // Retain just three organ samples across the two MAIN walks.
          // Output stores stay in their original order.
          FrameGroup lo, hi;
          float organ[3];
          if (__builtin_expect(stable_amplitudes, 0)) {
            WalkBanks<companion_mask, true>(
                high, companion, increment, x, lo, hi, organ, skip);
          } else {
            WalkBanks<companion_mask, false>(
                high, companion, increment, x, lo, hi, organ, skip);
          }
#pragma clang loop unroll(full)
          for (int j = 0; j < 3; ++j) {
#pragma clang fp reassociate(off)
            if (skip) {
              *out++ = ((current[j] * hi.b1[j] - lo.b2[j]) -
                  previous[j] * hi.b2[j]) + x[j] * lo.b1[j];
            } else {
              const float sum = x[j] * lo.b1[j] + current[j] * hi.b1[j];
              // The settled R3 sum used a negated upper-bank seed. Preserve
              // its subtraction order, including the sign of silent samples.
              if (stable_amplitudes) {
                *out++ = sum + (-previous[j] * hi.b2[j] - lo.b2[j]);
              } else {
                *out++ = sum - (lo.b2[j] + previous[j] * hi.b2[j]);
              }
              *companion_out++ = organ[j];
            }
          }
          size -= 3;
        }
        phase_ = phase;
      }
#endif
      if (skip) {
        const bool main = !(skip & 1);
        while (size--) {
          phase_ += next_frequency();
          if (phase_ >= 1.0f) {
            phase_ -= 1.0f;
          }
          const float x = SineNoWrap(phase_);
          const float two_x = 2.0f * x;
          if (main) {
            const float high_previous = SineWrappedCell(
                phase_ * static_cast<float>(first_harmonic_index +
                                            num_harmonics - 1) + 0.25f);
            const float high_current = SineWrappedCell(
                phase_ * static_cast<float>(first_harmonic_index +
                                            num_harmonics));
            float low_b1 = 0.0f;
            float low_b2 = 0.0f;
            float high_b1 = 0.0f;
            float high_b2 = 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
            for (int i = num_harmonics - 1; i >= 0; --i) {
              if (!stable_amplitudes) {
                amplitude_[i] += increment.low[i];
                high.amplitude_[i] += increment.high[i];
              }
              const float low_b = amplitude_[i] + two_x * low_b1 - low_b2;
              const float high_b =
                  high.amplitude_[i] + two_x * high_b1 - high_b2;
              low_b2 = low_b1;
              low_b1 = low_b;
              high_b2 = high_b1;
              high_b1 = high_b;
            }
            // Keep the main-only sum in the order pi32v2 used before unrolling.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
            {
#pragma clang fp reassociate(off)
              *out++ = ((high_current * high_b1 - low_b2) -
                  high_previous * high_b2) + x * low_b1;
            }
#else
            *out++ = (x * low_b1 - low_b2) +
                (high_current * high_b1 - high_previous * high_b2);
#endif
          } else {
            float companion_b1 = 0.0f;
            float companion_b2 = 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
            for (int i = num_harmonics - 1; i >= 0; --i) {
              if (!stable_amplitudes) {
                companion.amplitude_[i] += increment.GetCompanion(i);
              }
              const float companion_b = companion.amplitude_[i] +
                  two_x * companion_b1 - companion_b2;
              companion_b2 = companion_b1;
              companion_b1 = companion_b;
            }
            *companion_out++ = x * companion_b1 - companion_b2;
          }
        }
      } else
      if (stable_amplitudes) {
        const float* high_amps = high.amplitude_;
        const float* comp_amps = companion.amplitude_;
        const float* low_amps = amplitude_;
#if defined(__PI32V2__)
        // Keep the held loop's amplitude pointers in the low register
        // bank for short loads after inlining the ramped path.
        __asm__("" : "+w"(high_amps));
        __asm__("" : "+w"(comp_amps));
        __asm__("" : "+w"(low_amps));
#endif
        float phase = phase_;
        while (size--) {
          phase += next_frequency();
          if (phase >= 1.0f) {
            phase -= 1.0f;
          }
          const float x = SineNoWrap(phase);
          const float two_x = 2.0f * x;
          const float high_previous = SineWrappedCell(
              phase * static_cast<float>(first_harmonic_index +
                                          num_harmonics - 1) + 0.25f);
          const float high_current = SineWrappedCell(
              phase * static_cast<float>(first_harmonic_index +
                                          num_harmonics));
          float low_b1 = 0.0f;
          float low_b2 = 0.0f;
          float high_b1 = 0.0f;
          float high_b2 = 0.0f;
          float companion_b1 = 0.0f;
          float companion_b2 = 0.0f;
          // On R3 only one or two frames can be left after the three-frame
          // walks. Keep the tail compact.
#if defined(__clang__)
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#else
#pragma clang loop unroll_count(2)
#endif
#endif
          for (int i = num_harmonics - 1; i >= 0; --i) {
            const float low_b = low_amps[i] + two_x * low_b1 - low_b2;
            const float high_b =
                high_amps[i] + two_x * high_b1 - high_b2;
            // The organ's absent partials stay zero after settling too.
            const bool present = i >= 32 || ((companion_mask >> i) & 1u);
            const float companion_a = present ? comp_amps[i] : 0.0f;
            const float companion_b =
                companion_a + two_x * companion_b1 - companion_b2;
            low_b2 = low_b1;
            low_b1 = low_b;
            high_b2 = high_b1;
            high_b1 = high_b;
            companion_b2 = companion_b1;
            companion_b1 = companion_b;
          }
          *out++ = (x * low_b1 - low_b2) +
              (high_current * high_b1 - high_previous * high_b2);
          *companion_out++ = x * companion_b1 - companion_b2;
        }
        phase_ = phase;
      } else {
      while (size--) {
        phase_ += next_frequency();
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
        }
        const float x = SineNoWrap(phase_);
        const float two_x = 2.0f * x;
        const float high_previous = SineWrappedCell(
            phase_ * static_cast<float>(first_harmonic_index +
                                        num_harmonics - 1) + 0.25f);
        const float high_current = SineWrappedCell(
            phase_ * static_cast<float>(first_harmonic_index +
                                        num_harmonics));
        float low_b1 = 0.0f;
        float low_b2 = 0.0f;
        float high_b1 = 0.0f;
        float high_b2 = 0.0f;
        float companion_b1 = 0.0f;
        float companion_b2 = 0.0f;
        // On pi32v2 only the last zero to two frames reach this loop.
#if defined(__clang__)
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#else
#pragma clang loop unroll_count(2)
#endif
#endif
        for (int i = num_harmonics - 1; i >= 0; --i) {
          const float low = (amplitude_[i] += increment.low[i]);
          const float upper = (high.amplitude_[i] += increment.high[i]);
          const float aux =
              (companion.amplitude_[i] += increment.GetCompanion(i));
          const float low_b = low + two_x * low_b1 - low_b2;
          const float high_b = upper + two_x * high_b1 - high_b2;
          const float companion_b = aux + two_x * companion_b1 - companion_b2;
          low_b2 = low_b1;
          low_b1 = low_b;
          high_b2 = high_b1;
          high_b1 = high_b;
          companion_b2 = companion_b1;
          companion_b1 = companion_b;
        }
        *out++ = (x * low_b1 - low_b2) +
            (high_current * high_b1 - high_previous * high_b2);
        *companion_out++ = x * companion_b1 - companion_b2;
      }
      }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      frequency_ = pitch;
#endif
#endif
    }

    high.phase_ = companion.phase_ = phase_;
    high.frequency_ = companion.frequency_ = frequency_;
    return true;
  }

 private:
#if FM1_HARMONIC_CLENSHAW && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  struct FrameGroup {
    float b1[3], b2[3];
  };

  // Compiling the two cases separately lets settled banks reuse a single
  // coefficient across three frames without reading or updating a ramp.
  template<uint32_t companion_mask, bool stable, typename Increment>
  __attribute__((always_inline)) void WalkBanks(
      HarmonicOscillator& high, HarmonicOscillator& companion,
      const Increment& increment, const float* x,
      FrameGroup& lo, FrameGroup& hi, float* organ, uint8_t skip) {
    if (!skip) {
      FrameGroup aux;
      WalkFrames<companion_mask, stable>(
          companion.amplitude_, increment.companion, x, &aux);
#pragma clang loop unroll(full)
      for (int j = 0; j < 3; ++j) {
#pragma clang fp reassociate(off)
        organ[j] = x[j] * aux.b1[j] - aux.b2[j];
      }
    }
    float* low = amplitude_;
    float* upper = high.amplitude_;
#if defined(__PI32V2__)
    // Low registers allow short coefficient loads and stores.
    __asm__("" : "+w"(low));
    __asm__("" : "+w"(upper));
#endif
    WalkFrames<~0u, stable>(low, increment.low, x, &lo);
    WalkFrames<~0u, stable>(upper, increment.high, x, &hi);
  }

  // A zero mask bit means the caller never supplies that partial.
  // Keep its recurrence step but omit the coefficient traffic.
  template<uint32_t mask, bool stable>
  static __attribute__((always_inline)) void WalkFrames(
      float* a, const float* delta, const float* x, FrameGroup* result) {
#pragma clang fp reassociate(off)
    float b1[3] = {}, b2[3] = {};
    float two_x[3];
#pragma clang loop unroll(full)
    for (int j = 0; j < 3; ++j) two_x[j] = 2.0f * x[j];
#pragma clang loop unroll(full)
    for (int i = num_harmonics - 1; i >= 0; --i) {
      const bool present = i >= 32 || ((mask >> i) & 1u);
      float value = present ? a[i] : 0.0f;
      const float step = !stable && present
          ? delta[RampIndex<mask>(i)] : 0.0f;
#pragma clang loop unroll(full)
      for (int j = 0; j < 3; ++j) {
        if (!stable) value += step;
        // Both recurrence terms start at zero for the highest partial.
        const float b = i == num_harmonics - 1 ? value :
            (two_x[j] * b1[j] - b2[j]) + value;
        b2[j] = b1[j];
        b1[j] = b;
      }
      // Keep the three recurrence states in the upper register bank.
      // This leaves low registers for the compiler to pair short loads
      // and stores with arithmetic. The constraint emits no instruction.
#if defined(__PI32V2__)
      __asm__ volatile("" : "+W"(b1[0]), "+W"(b1[1]), "+W"(b1[2]));
#else
      __asm__ volatile("" : "+r"(b1[0]), "+r"(b1[1]), "+r"(b1[2]));
#endif
      if (!stable && present) a[i] = value;
    }
    for (int j = 0; j < 3; ++j) {
      result->b1[j] = b1[j];
      result->b2[j] = b2[j];
    }
  }
#endif

#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
  __attribute__((always_inline))
#endif
  static inline float TemporalAmplitudeAttenuation(float normalized_frequency) {
#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
#if PLAITS_INTERNAL_SAMPLE_RATE == 48000 || PLAITS_INTERNAL_SAMPLE_RATE == 44100
    return 1.0f - normalized_frequency * 2.0f;
#else
    if (normalized_frequency >= 0.5f) {
      return 0.0f;
    }
    return 1.0f - (normalized_frequency * 2.0f) *
        (kSampleRate / 48000.0f);
#endif
#else
    return HarmonicAmplitudeAttenuation(normalized_frequency);
#endif
  }

#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
  __attribute__((always_inline))
#endif
  static inline float TemporalSine(float phase) {
#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
    float index = phase - static_cast<float>(static_cast<int32_t>(phase));
    index *= kSineLUTSize;
    const int32_t index_integral = static_cast<int32_t>(index);
    const float index_fractional =
        index - static_cast<float>(index_integral);
    const float a = lut_sine[index_integral];
    const float b = lut_sine[index_integral + 1];
    return a + (b - a) * index_fractional;
#else
    return Sine(phase);
#endif
  }

#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
  __attribute__((always_inline))
#endif
  static inline float TemporalSineNoWrap(float phase) {
#if FM1_HARMONIC_TEMPORAL_RAM && defined(FM1_DEVICE)
    float index = phase * kSineLUTSize;
    const int32_t index_integral = static_cast<int32_t>(index);
    const float index_fractional =
        index - static_cast<float>(index_integral);
    const float a = lut_sine[index_integral];
    const float b = lut_sine[index_integral + 1];
    return a + (b - a) * index_fractional;
#else
    return SineNoWrap(phase);
#endif
  }

  // Keep this opt-in placement local to the temporal renderer. It has no
  // external DSP callees and reads the shared sine table from RAM.
  template<int first_harmonic_index>
#if FM1_HARMONIC_TEMPORAL_RAM_PLACEMENT && defined(FM1_DEVICE)
  FM1_HARMONIC_TEMPORAL_RAM_CODE
#endif
  bool RenderTemporal(
      float frequency,
      const float* amplitudes,
      float* out,
      size_t size) {
    // The first bank already needs only one sine lookup per sample. Restrict
    // the experiment to the higher bank, where block seeding amortizes its
    // direct starting-phase lookups and avoids the per-sample high-order seeds.
    if (size == 0 || first_harmonic_index == 1) {
      return false;
    }
    if (frequency >= 0.5f) {
      frequency = 0.5f;
    }

    // A blockwise temporal recurrence assumes a constant phase increment
    // inside each sub-block. Bound the worst-case phase curvature at the
    // highest retained partial to 0.02 cycles. Large pitch changes use the
    // exact source recurrence below, preserving its note-transition behavior.
    const float frequency_step = (frequency - frequency_) /
        static_cast<float>(size);
    const float block = static_cast<float>(FM1_HARMONIC_TEMPORAL_BLOCK_SIZE);
    const float highest_partial = static_cast<float>(
        first_harmonic_index + num_harmonics - 1);
    if (__builtin_fabsf(frequency_step) * block * block * highest_partial >
        0.16f) {
      return false;
    }

    float amplitude_increment[num_harmonics];
    for (int i = 0; i < num_harmonics; ++i) {
      float f = frequency * static_cast<float>(first_harmonic_index + i);
      if (f >= 0.5f) {
        f = 0.5f;
      }
      amplitude_increment[i] =
          (amplitudes[i] * TemporalAmplitudeAttenuation(f) - amplitude_[i]) /
          static_cast<float>(size);
    }

    float frequency_value = frequency_;
    float sums[FM1_HARMONIC_TEMPORAL_BLOCK_SIZE];
    float first_sample[num_harmonics];
    float second_sample[num_harmonics];
    float recurrence[num_harmonics];

    size_t offset = 0;
    while (offset < size) {
      size_t count = size - offset;
      if (count > FM1_HARMONIC_TEMPORAL_BLOCK_SIZE) {
        count = FM1_HARMONIC_TEMPORAL_BLOCK_SIZE;
      }

      float first_phase = 0.0f;
      float second_phase = 0.0f;
      float frequency_sum = 0.0f;
      for (size_t j = 0; j < count; ++j) {
        frequency_value += frequency_step;
        const float increment = frequency_value;
        frequency_sum += increment;
        phase_ += increment;
        if (phase_ >= 1.0f) {
          phase_ -= 1.0f;
        }
        if (j == 0) {
          first_phase = phase_;
        } else if (j == 1) {
          second_phase = phase_;
        }
      }
      if (count == 1) {
        second_phase = first_phase;
      }
      const float average_frequency = frequency_sum /
          static_cast<float>(count);

      // Seed each block from the exact fundamental phase. The spatial
      // Chebyshev recurrence is retained here, so only the time evolution
      // within the bounded block uses the temporal recurrence.
      const float two_x = 2.0f * TemporalSineNoWrap(first_phase);
      float previous;
      float current;
      if (first_harmonic_index == 1) {
        previous = 1.0f;
        current = two_x * 0.5f;
      } else {
        previous = TemporalSine(
            first_phase * static_cast<float>(first_harmonic_index - 1) +
            0.25f);
        current = TemporalSine(
            first_phase * static_cast<float>(first_harmonic_index));
      }
      for (int i = 0; i < num_harmonics; ++i) {
        first_sample[i] = current;
        const float temp = current;
        current = two_x * current - previous;
        previous = temp;
      }

      const float two_x_next = 2.0f * TemporalSineNoWrap(second_phase);
      if (first_harmonic_index == 1) {
        previous = 1.0f;
        current = two_x_next * 0.5f;
      } else {
        previous = TemporalSine(
            second_phase * static_cast<float>(first_harmonic_index - 1) +
            0.25f);
        current = TemporalSine(
            second_phase * static_cast<float>(first_harmonic_index));
      }
      for (int i = 0; i < num_harmonics; ++i) {
        second_sample[i] = current;
        const float temp = current;
        current = two_x_next * current - previous;
        previous = temp;
      }

      for (int i = 0; i < num_harmonics; ++i) {
        const float partial_frequency = average_frequency *
            static_cast<float>(first_harmonic_index + i);
          recurrence[i] = 2.0f * TemporalSine(partial_frequency + 0.25f);
      }

      for (size_t j = 0; j < count; ++j) {
        sums[j] = 0.0f;
      }
      for (int i = 0; i < num_harmonics; ++i) {
        float wave_previous = first_sample[i];
        float wave_current = second_sample[i];
        float amplitude = amplitude_[i];
        const float coefficient = recurrence[i];
        for (size_t j = 0; j < count; ++j) {
          const float wave = j == 0 ? wave_previous : wave_current;
          amplitude += amplitude_increment[i];
          sums[j] += amplitude * wave;
          if (j >= 1) {
            const float next = coefficient * wave_current - wave_previous;
            wave_previous = wave_current;
            wave_current = next;
          }
        }
        amplitude_[i] = amplitude;
      }

      if (first_harmonic_index == 1) {
        for (size_t j = 0; j < count; ++j) {
          out[offset + j] = sums[j];
        }
      } else {
        for (size_t j = 0; j < count; ++j) {
          out[offset + j] += sums[j];
        }
      }
      offset += count;
    }
    frequency_ = frequency_value;
    return true;
  }

#if FM1_HARMONIC_TRIPLE_RAM
  static inline __attribute__((always_inline)) bool SameBits(const float& a, const float& b) {
#else
  static inline bool SameBits(const float& a, const float& b) {
#endif
    static_assert(sizeof(float) == sizeof(uint32_t),
                  "harmonic state comparison expects 32-bit floats");
    uint32_t a_bits;
    uint32_t b_bits;
    __builtin_memcpy(&a_bits, &a, sizeof(a_bits));
    __builtin_memcpy(&b_bits, &b, sizeof(b_bits));
    return a_bits == b_bits;
  }

  // Oscillator state.
  float phase_;

  // For interpolation of parameters.
  float frequency_;
  float amplitude_[num_harmonics];
  float stable_target_[num_harmonics];
  bool stable_target_valid_;
  bool stable_amplitude_settled_;
  
  DISALLOW_COPY_AND_ASSIGN(HarmonicOscillator);
};

#if FM1_HARMONIC_TRIPLE_RAM
// Keep the target RAM entry reachable across XIP/RAM branch range. The
// volatile typed member pointer deliberately preserves the indirect call;
// on host builds it exercises the same call bridge without a RAM section.
template<int num_harmonics, int first_harmonic_index>
inline __attribute__((always_inline)) bool RenderTripleRamBridge(
    HarmonicOscillator<num_harmonics>& oscillator,
    HarmonicOscillator<num_harmonics>& high,
    HarmonicOscillator<num_harmonics>& companion,
    float frequency,
    const float* amplitudes,
    float* out,
    const float* high_amplitudes,
    const float* companion_amplitudes,
    float* companion_out,
    size_t size,
    uint8_t skip = 0,
    bool same_targets = false) {
  typedef bool (HarmonicOscillator<num_harmonics>::*TripleRenderer)(
      HarmonicOscillator<num_harmonics>&,
      HarmonicOscillator<num_harmonics>&,
      float,
      const float*,
      float*,
      const float*,
      const float*,
      float*,
      size_t,
      uint8_t,
      bool);
  TripleRenderer volatile renderer =
      &HarmonicOscillator<num_harmonics>::template
          RenderTriple<first_harmonic_index>;
  return (oscillator.*renderer)(high, companion, frequency, amplitudes, out,
      high_amplitudes, companion_amplitudes, companion_out, size, skip,
      same_targets);
}
#endif

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
