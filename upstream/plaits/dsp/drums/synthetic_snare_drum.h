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
// Naive snare drum model (two modulated oscillators + filtered noise).
// Uses a few magic numbers taken from the 909 schematics:
// - Ratio between the two modes of the drum set to 1.47.
// - Funky coupling between the two modes.
// - Noise coloration filters and envelope shapes for the snare.

#ifndef PLAITS_DSP_DRUMS_SYNTHETIC_SNARE_DRUM_H_
#define PLAITS_DSP_DRUMS_SYNTHETIC_SNARE_DRUM_H_

#include <algorithm>
#include <stdint.h>
#include <string.h>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/noise/random_blocks.h"

#include <float.h>

namespace plaits {

static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
                  FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
              "snare reciprocal bit seed requires IEEE-754 binary32");

class SyntheticSnareDrum {
 public:
  SyntheticSnareDrum() { }
  ~SyntheticSnareDrum() { }

  PLAITS_COLD_INIT_ATTR void Init() {
    phase_[0] = 0.0f;
    phase_[1] = 0.0f;
    drum_amplitude_ = 0.0f;
    snare_amplitude_ = 0.0f;
    fm_ = 0.0f;
    hold_counter_ = 0;
    sustain_gain_ = 0.0f;
    decay_coefficients_cached_ = false;
    filter_frequency_cached_ = false;

    drum_lp_.Init();
    snare_hp_.Init();
    snare_lp_.Init();
  }
  
  inline float DistortedSine(float phase) {
    return DistortedSineImpl<false>(phase);
  }

  template<bool bounded>
  __attribute__((always_inline)) inline float DistortedSineImpl(float phase) {
    float triangle = FiniteMin(phase, 1.0f - phase) * 4.0f - 1.3f;
    float denominator = 1.0f + __builtin_fabsf(triangle);
    if (bounded || __builtin_expect(denominator <= 4.0f, 1)) {
      // The denominator is positive and bounded here. This IEEE-754 bit seed
      // plus one Newton step gives about 0.255% maximum reciprocal error over
      // [1, 4]. Keep the exact divide for unusual out-of-range phases.
      uint32_t bits;
      __builtin_memcpy(&bits, &denominator, sizeof(bits));
      bits = 0x7ef311c3u - bits;
      float reciprocal;
      __builtin_memcpy(&reciprocal, &bits, sizeof(reciprocal));
      reciprocal *= 2.0f - denominator * reciprocal;
      // Keep the rounded Newton result in a register before applying gain.
      // Reassociation across this point can change the oscillator waveform.
      __asm__ volatile("" : "+r"(reciprocal));
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      {
#pragma clang fp reassociate(off)
        return triangle * (reciprocal + reciprocal);
      }
#else
      return (2.0f * triangle) * reciprocal;
#endif
    }
    return 2.0f * triangle / (1.0f + __builtin_fabsf(triangle));
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float fm_amount,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size) {
    if (sustain) RenderImpl<true, false>(trigger, accent, f0, fm_amount, decay, snappy, out, size, nullptr);
    else RenderImpl<false, false>(trigger, accent, f0, fm_amount, decay, snappy, out, size, nullptr);
  }

  void Render(
      bool sustain, bool trigger, float accent, float f0, float fm_amount,
      float decay, float snappy, float* PLAITS_RENDER_OUT_RESTRICT out, size_t size,
      uint32_t* local_random_state, bool in_blocks = false) {
    if (sustain) RenderImpl<true, true>(trigger, accent, f0, fm_amount, decay, snappy, out, size, local_random_state, in_blocks);
    else RenderImpl<false, true>(trigger, accent, f0, fm_amount, decay, snappy, out, size, local_random_state, in_blocks);
  }

  template <bool sustain, bool local_random>
  void RenderImpl(
      bool trigger,
      float accent,
      float f0,
      float fm_amount,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size,
      uint32_t* local_random_state,
      bool in_blocks = false) {
    const float decay_xt = decay * (1.0f + decay * (decay - 1.0f));
    fm_amount *= fm_amount;
    const bool update_cached_coefficients = !decay_coefficients_cached_ ||
        cached_decay_ != decay ||
        cached_fm_amount_ != fm_amount || cached_snappy_ != snappy;
    if (update_cached_coefficients) {
      cached_decay_ = decay;
      cached_fm_amount_ = fm_amount;
      cached_snappy_ = snappy;
      cached_drum_decay_ratio_ = stmlib::SemitonesToRatio(
          -decay_xt * 72.0f - fm_amount * 12.0f + snappy * 7.0f);
      cached_snare_decay_ratio_ = stmlib::SemitonesToRatio(
          -decay * 60.0f - snappy * 7.0f);
    }
    const float drum_decay_ratio = cached_drum_decay_ratio_;
    const float snare_decay_ratio = cached_snare_decay_ratio_;
    const float drum_decay = 1.0f - 1.0f / (0.015f * kSampleRate) * \
        drum_decay_ratio;
    const float snare_decay = 1.0f - 1.0f / (0.01f * kSampleRate) * \
        snare_decay_ratio;
    const float fm_decay = 1.0f - 1.0f / (0.007f * kSampleRate);
    
    snappy = snappy * 1.1f - 0.05f;
    snappy = FiniteClamp(snappy, 0.0f, 1.0f);
    
    if (update_cached_coefficients) {
      cached_drum_level_ = stmlib::Sqrt(1.0f - snappy);
      cached_snare_level_ = stmlib::Sqrt(snappy);
      decay_coefficients_cached_ = true;
    }
    const float drum_level = cached_drum_level_;
    const float snare_level = cached_snare_level_;
    
    const float snare_f_min = FiniteMin(10.0f * f0, 0.5f);
    const float snare_f_max = FiniteMin(35.0f * f0, 0.5f);

    const bool update_filter_frequency =
        !filter_frequency_cached_ || cached_filter_f0_ != f0;
    if (update_filter_frequency) {
      cached_filter_f0_ = f0;
      snare_hp_.set_f<stmlib::FREQUENCY_FAST>(snare_f_min);
      drum_lp_.set_f<stmlib::FREQUENCY_FAST>(3.0f * f0);
      filter_frequency_cached_ = true;
    }
    // The private low-pass coefficients depend only on f0 and snappy.
    // Reuse the existing cache keys, including the first-call invalidation.
    if (update_filter_frequency || update_cached_coefficients)
    snare_lp_.set_f_q<stmlib::FREQUENCY_FAST>(snare_f_max,
        0.5f + 2.0f * snappy);
    
    if (trigger) {
      snare_amplitude_ = drum_amplitude_ = 0.3f + 0.7f * accent;
      fm_ = 1.0f;
      phase_[0] = phase_[1] = 0.0f;
      hold_counter_ = static_cast<int>((0.04f + decay * 0.03f) * kSampleRate);
    }
    
    stmlib::ParameterInterpolator sustain_gain(
        &sustain_gain_,
        accent * decay,
        size);
    float reset_noise_amount = (0.125f - f0) * 8.0f;
    reset_noise_amount = FiniteClamp(reset_noise_amount, 0.0f, 1.0f);
    reset_noise_amount *= reset_noise_amount;
    reset_noise_amount *= fm_amount;
    // The reset offset has only three values. Its minimum bounds
    // both thresholds, including the uncoupled oscillator's wrap.
    const float reset_step = reset_noise_amount * 0.025f;
    const float first_reset = 1.0f - 2.0f * reset_step;

    // The noise filters are independent of the oscillators. Filter into
    // the output buffer first so their state stays out of the drum loop.
    // The oscillator consumes no random draws.
    uint32_t rng = local_random ? *local_random_state : 0;
    float* cursor = out;
    const auto filter_noise = [&](size_t frames) __attribute__((always_inline)) {
      for (size_t i = 0; i < frames; ++i) {
        float noise = KitRandomFloat<local_random>(&rng);
        float snare;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Inline the short tail as well as the native groups.
        [[clang::always_inline]]
#endif
        snare = snare_lp_.Process<stmlib::FILTER_MODE_LOW_PASS>(noise);
        snare = snare_hp_.Process<stmlib::FILTER_MODE_HIGH_PASS>(snare);
        cursor[i] = snare;
      }
      cursor += frames;
    };
    // Four consecutive draws let R3 overlap the random sequence with
    // both filter recurrences. The native block sizes need no tail.
    size_t remaining = size;
    while (remaining) {
      size_t n = in_blocks ? kBlockSize : remaining;
      remaining -= n;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      while (n >= 4) {
        filter_noise(4);
        n -= 4;
      }
#endif
      if (__builtin_expect(n != 0, 0)) filter_noise(n);
      // The other blocks are the analog snare's.
      if (in_blocks) rng = SkipRandomBlock(rng);
    }
    float phase_a = phase_[0];
    float phase_b = phase_[1];
    float drum_amplitude = drum_amplitude_;
    float snare_amplitude = snare_amplitude_;
    float fm_state = fm_;
    int hold_counter = hold_counter_;
    const auto run = [&](bool held, bool bounded) __attribute__((always_inline)) {
      while (size--) {
        if (sustain) {
          snare_amplitude = sustain_gain.Next();
          drum_amplitude = snare_amplitude;
          fm_state = 0.0f;
        } else {
          // Compute all D envelopes.
          // The envelope for the drum has a very long tail.
          // The envelope for the snare has a "hold" stage which lasts between
          // 40 and 70 ms
          drum_amplitude *= (bounded || drum_amplitude > 0.03f || !(size & 1))
              ? drum_decay
              : 1.0f;
          if (!held) {
            if (hold_counter) {
              --hold_counter;
            } else {
              snare_amplitude *= snare_decay;
            }
          }
          fm_state *= fm_decay;
        }

        // The 909 circuit has a funny kind of oscillator coupling - the signal
        // leaving Q40's collector and resetting all oscillators allow some
        // intermodulation.
        const float previous_a = phase_a;
        const float previous_b = phase_b;
        float f = f0 * (1.0f + fm_amount * (4.0f * fm_state));
        phase_a += f;
        phase_b += f * 1.47f;
        if (__builtin_expect(
                phase_a >= first_reset || phase_b >= first_reset, 0)) {
          if (reset_noise_amount > 0.1f) {
            float reset_noise = 0.0f;
            reset_noise += previous_a > 0.5f ? -1.0f : 1.0f;
            reset_noise += previous_b > 0.5f ? -1.0f : 1.0f;
            reset_noise *= reset_step;
            if (phase_a >= 1.0f + reset_noise) phase_a = 1.0f - phase_a;
            if (phase_b >= 1.0f + reset_noise) phase_b = 1.0f - phase_b;
          } else {
            if (phase_a >= 1.0f) phase_a -= 1.0f;
            if (phase_b >= 1.0f) phase_b -= 1.0f;
          }
        }

        float drum;
        {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
          drum = -0.1f;
          drum += (bounded ? DistortedSineImpl<true>(phase_a)
                           : DistortedSine(phase_a)) * 0.60f;
          drum += (bounded ? DistortedSineImpl<true>(phase_b)
                           : DistortedSine(phase_b)) * 0.25f;
          drum *= drum_amplitude * drum_level;
          drum = drum_lp_.Process<stmlib::FILTER_MODE_LOW_PASS>(drum);
        }

        float snare = *out;
        snare = (snare + 0.1f) * (snare_amplitude + fm_state) * snare_level;

        *out++ = snare + drum;  // It's a snare, it's a drum, it's a snare drum.
      }
    };
    // A full block inside the hold stage has constant snare amplitude.
    // Leave the drum and FM envelopes running for every sample.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // FM starts at one and only decays. The larger phase step is at
    // most 0.05 * 5 * 1.47 = 0.3675. A reset threshold in [0.95, 1.05]
    // keeps both phases in [-0.42, 1.05] after wrapping or reflection,
    // so the distorted sine denominator remains below four. Also
    // 0.04 * 0.99^24 and 0.05 * 0.99^48 exceed the alternate decay
    // threshold of 0.03.
    if (!sustain && hold_counter >= static_cast<int>(size) &&
        f0 > 0.0f && f0 <= 0.05f && fm_amount <= 1.0f &&
        phase_a >= -0.42f && phase_b >= -0.42f &&
        phase_a <= 1.05f && phase_b <= 1.05f &&
        drum_amplitude >= (size <= 24 ? 0.04f : 0.05f) &&
        size <= 48 && drum_decay >= 0.99f) {
      hold_counter -= static_cast<int>(size);
      run(true, true);
#else
    if (!sustain && hold_counter >= static_cast<int>(size)) {
      hold_counter -= static_cast<int>(size);
      run(true, false);
#endif
    } else {
      run(false, false);
    }
    hold_counter_ = hold_counter;
    fm_ = fm_state;
    snare_amplitude_ = snare_amplitude;
    drum_amplitude_ = drum_amplitude;
    phase_[1] = phase_b;
    phase_[0] = phase_a;
    if (local_random) *local_random_state = rng;
  }

 private:
  float phase_[2];
  float drum_amplitude_;
  float snare_amplitude_;
  float fm_;
  float sustain_gain_;
  int hold_counter_;
  
  stmlib::OnePole drum_lp_;
  stmlib::OnePole snare_hp_;
  stmlib::Svf snare_lp_;
  float cached_decay_;
  float cached_fm_amount_;
  float cached_snappy_;
  float cached_drum_decay_ratio_;
  float cached_snare_decay_ratio_;
  float cached_drum_level_;
  float cached_snare_level_;
  float cached_filter_f0_;
  bool decay_coefficients_cached_;
  bool filter_frequency_cached_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticSnareDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_SYNTHETIC_SNARE_DRUM_H_
