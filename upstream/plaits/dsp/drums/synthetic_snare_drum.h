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

namespace plaits {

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
    const float triangle = FiniteMin(phase, 1.0f - phase) * 4.0f - 1.3f;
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

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static constexpr float kWordUnit = 4294967296.0f;

  // Low-pass then high-pass noise. The oscillators draw no random number,
  // so the filters run first and leave their result in the output, in units
  // of the random words. The filters are linear and far from the subnormal
  // range, so the power of two passes through every rounding.
  __attribute__((noinline)) uint32_t RenderSnare(
      uint32_t rng, float* out, size_t size, bool in_blocks) {
#pragma clang fp reassociate(off)
    float r = snare_lp_.r(), g = snare_lp_.g(), h = snare_lp_.h();
    const stmlib::Svf::History history = snare_lp_.history();
    float s1 = history.s1 * kWordUnit, s2 = history.s2 * kWordUnit;
    float hp_g = snare_hp_.g, hp_gi = snare_hp_.gi;
    float hp_state = snare_hp_.state * kWordUnit;
    uint32_t multiplier = 1664525u, increment = 1013904223u;
    float offset = 0.1f * kWordUnit;
    KeepValue(multiplier, increment, offset);
    const auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      rng = rng * multiplier + increment;
      const float noise = static_cast<float>(rng);
      const float d = g * ((noise - r * s1 - g * s1 - s2) * h);
      const float bp = d + s1;
      s1 = d + bp;
      const float lp = g * bp + s2;
      s2 = g * bp + lp;
      const float smooth = (hp_g * lp + hp_state) * hp_gi;
      const float bright = lp - smooth;
      hp_state = hp_g * bright + smooth;
      // The offset of the snare VCA.
      *out++ = bright + offset;
    };
    while (size) {
      size_t frames = in_blocks ? kBlockSize : size;
      size -= frames;
      for (; frames >= 6; frames -= 6) {
        step();
        step();
        step();
        step();
        step();
        step();
      }
      while (__builtin_expect(frames != 0, 0)) {
        step();
        --frames;
      }
      // The other blocks are the analog snare's.
      if (in_blocks) rng = SkipRandomBlock(rng);
    }
    const float scale = 1.0f / kWordUnit;
    snare_lp_.set_history({s1 * scale, s2 * scale});
    snare_hp_.state = hp_state * scale;
    return rng;
  }

  // The two coupled oscillators, all envelopes and the final mix.
  __attribute__((noinline)) void RenderDrum(
      float f0, float fm_amount, float drum_decay, float snare_decay,
      float fm_decay, float drum_level, float snare_level,
      float reset_noise_amount, float* out, size_t size) {
#pragma clang fp reassociate(off)
    // The reset offset has only three values. Its minimum bounds
    // both thresholds, including the uncoupled oscillator's wrap.
    float reset_step = reset_noise_amount * 0.025f;
    float first_reset = 1.0f - 2.0f * reset_step;
    float fm_gain = 4.0f * fm_amount;
    float ratio = 1.47f, one = 1.0f, offset = 0.1f;
    // The snare arrives in units of the random words. Scale its level
    // instead, unless a long tail could bring the product to a subnormal.
    if (snare_amplitude_ + fm_ > 1.0e-25f) {
      snare_level *= 1.0f / kWordUnit;
    } else {
#pragma clang loop unroll(disable)
      for (size_t i = 0; i < size; ++i) out[i] *= 1.0f / kWordUnit;
    }
    // Each distorted sine is 2x / (1 + |x|) with x = 4m - 1.3. Dividing x
    // and the denominator by four is exact, and so is doubling the gains.
    float quarter = 0.25f, fold = 1.3f * 0.25f, threshold = 0.03f;
    float gain_a = 0.60f * 2.0f, gain_b = 0.25f * 2.0f;
    float lp_g = drum_lp_.g, lp_gi = drum_lp_.gi;
    KeepValue(fold, f0, lp_g, reset_step, offset, fm_decay, ratio, quarter,
        gain_b, one, lp_gi, drum_decay, threshold, gain_a, drum_level,
        first_reset, snare_level, fm_gain, snare_decay);
    float phase_a = phase_[0], phase_b = phase_[1];
    float drum_amplitude = drum_amplitude_;
    float snare_amplitude = snare_amplitude_;
    float fm = fm_;
    float low = drum_lp_.state;
    const auto step = [&](float decay, bool always) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      // The envelope for the drum has a very long tail.
      // The envelope for the snare has a "hold" stage which lasts between
      // 40 and 70 ms
      if (always || drum_amplitude > threshold) drum_amplitude *= drum_decay;
      snare_amplitude *= decay;
      fm *= fm_decay;

      // The 909 circuit has a funny kind of oscillator coupling - the signal
      // leaving Q40's collector and resetting all oscillators allow some
      // intermodulation.
      const float previous_a = phase_a;
      const float previous_b = phase_b;
      const float f = f0 * (one + fm_gain * fm);
      phase_a += f;
      phase_b += f * ratio;
      if (__builtin_expect(
              phase_a >= first_reset || phase_b >= first_reset, 0)) {
        ResetPhases(reset_noise_amount > 0.1f, reset_step, previous_a,
            previous_b, &phase_a, &phase_b);
      }
      float a = one - phase_a;
      float b = one - phase_b;
      a = FiniteMin(phase_a, a);
      b = FiniteMin(phase_b, b);
      a -= fold;
      float da = quarter + __builtin_fabsf(a);
      b -= fold;
      float db = quarter + __builtin_fabsf(b);
      a /= da;
      b /= db;
      a *= gain_a;
      b *= gain_b;
      a -= offset;
      float level = drum_amplitude * drum_level;
      a += b;
      a *= level;
      float lp = lp_g * a;
      lp += low;
      lp *= lp_gi;
      low = a - lp;
      low *= lp_g;
      low += lp;
      // It's a snare, it's a drum, it's a snare drum.
      float open = snare_amplitude + fm;
      float noise = *out;
      noise *= open;
      noise *= snare_level;
      noise += lp;
      *out++ = noise;
    };
    // Below the threshold the drum decays on every other sample, counted
    // from the end of the call. While the snare is held it decays by one.
    int hold = hold_counter_;
    while (size) {
      size_t n = size;
      float decay = snare_decay;
      if (hold) {
        n = std::min(n, static_cast<size_t>(hold));
        hold -= static_cast<int>(n);
        decay = 1.0f;
      }
      const size_t end = size - n;
      while (size != end) {
        if (__builtin_expect(!(size & 1) && size - end > 1, 1)) {
          // The pair keeps the same parity until this hold segment ends.
          do {
            step(decay, false);
            step(decay, true);
            size -= 2;
          } while (size - end >= 2);
        } else {
          --size;
          step(decay, !(size & 1));
        }
      }
    }
    hold_counter_ = hold;
    fm_ = fm;
    snare_amplitude_ = snare_amplitude;
    drum_amplitude_ = drum_amplitude;
    phase_[0] = phase_a;
    phase_[1] = phase_b;
    drum_lp_.state = low;
  }

  static __attribute__((always_inline)) inline void ResetPhases(
      bool coupled, float reset_step, float previous_a, float previous_b,
      float* a, float* b) {
#pragma clang fp reassociate(off)
    if (coupled) {
      float reset = previous_a > 0.5f ? -1.0f : 1.0f;
      reset += previous_b > 0.5f ? -1.0f : 1.0f;
      reset *= reset_step;
      if (*a >= 1.0f + reset) *a = 1.0f - *a;
      if (*b >= 1.0f + reset) *b = 1.0f - *b;
    } else {
      if (*a >= 1.0f) *a -= 1.0f;
      if (*b >= 1.0f) *b -= 1.0f;
    }
  }
#endif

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
      snare_hp_.set_f(snare_f_min);
      drum_lp_.set_f(3.0f * f0);
      filter_frequency_cached_ = true;
    }
    // The private low-pass coefficients depend only on f0 and snappy.
    // Reuse the existing cache keys, including the first-call invalidation.
    if (update_filter_frequency || update_cached_coefficients) {
      snare_lp_.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
          snare_f_max, 0.5f + 2.0f * snappy);
    }
    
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

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (local_random && !sustain) {
      *local_random_state = RenderSnare(
          *local_random_state, out, size, in_blocks);
      RenderDrum(f0, fm_amount, drum_decay, snare_decay, fm_decay,
          drum_level, snare_level, reset_noise_amount, out, size);
      return;
    }
#endif

    // The noise filters are independent of the oscillators. Filter into
    // the output buffer first so their state stays out of the drum loop.
    // The oscillator consumes no random draws.
    uint32_t rng = local_random ? *local_random_state : 0;
    float* cursor = out;
    size_t remaining = size;
    while (remaining) {
      size_t frames = in_blocks ? kBlockSize : remaining;
      remaining -= frames;
      while (frames--) {
        const float noise = KitRandomFloat<local_random>(&rng);
        const float snare =
            snare_lp_.Process<stmlib::FILTER_MODE_LOW_PASS>(noise);
        *cursor++ = snare - snare_hp_.LowPass(snare);
      }
      // The other blocks are the analog snare's.
      if (in_blocks) rng = SkipRandomBlock(rng);
    }
    float phase_a = phase_[0];
    float phase_b = phase_[1];
    float drum_amplitude = drum_amplitude_;
    float snare_amplitude = snare_amplitude_;
    float fm_state = fm_;
    int hold_counter = hold_counter_;
    const auto run = [&](bool held) __attribute__((always_inline)) {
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
          drum_amplitude *= (drum_amplitude > 0.03f || !(size & 1))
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
          drum = -0.1f;
          drum += DistortedSine(phase_a) * 0.60f;
          drum += DistortedSine(phase_b) * 0.25f;
          drum *= drum_amplitude * drum_level;
          drum = drum_lp_.LowPass(drum);
        }

        float snare = *out;
        snare = (snare + 0.1f) * (snare_amplitude + fm_state) * snare_level;

        *out++ = snare + drum;  // It's a snare, it's a drum, it's a snare drum.
      }
    };
    // A full block inside the hold stage has constant snare amplitude.
    // Leave the drum and FM envelopes running for every sample.
    if (!sustain && hold_counter >= static_cast<int>(size)) {
      hold_counter -= static_cast<int>(size);
      run(true);
    } else {
      run(false);
    }
    hold_counter_ = hold_counter;
    fm_ = fm_state;
    snare_amplitude_ = snare_amplitude;
    drum_amplitude_ = drum_amplitude;
    phase_[1] = phase_b;
    phase_[0] = phase_a;
    if (local_random) *local_random_state = rng;
  }

  // What a snare carries from one render to the next. The coefficients are
  // recomputed by the next render, and the sustain gain is never used.
  struct SavedState {
    float phase[2];
    float drum_amplitude;
    float snare_amplitude;
    float fm;
    int32_t hold_counter;
    float drum_lp;
    float snare_hp;
    stmlib::Svf::History snare_lp;
  };

  void SaveState(SavedState* dest) const {
    dest->phase[0] = phase_[0];
    dest->phase[1] = phase_[1];
    dest->drum_amplitude = drum_amplitude_;
    dest->snare_amplitude = snare_amplitude_;
    dest->fm = fm_;
    dest->hold_counter = hold_counter_;
    dest->drum_lp = drum_lp_.state;
    dest->snare_hp = snare_hp_.state;
    dest->snare_lp = snare_lp_.history();
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    phase_[0] = src.phase[0];
    phase_[1] = src.phase[1];
    drum_amplitude_ = src.drum_amplitude;
    snare_amplitude_ = src.snare_amplitude;
    fm_ = src.fm;
    hold_counter_ = src.hold_counter;
    drum_lp_.state = src.drum_lp;
    snare_hp_.state = src.snare_hp;
    snare_lp_.set_history(src.snare_lp);
  }

 private:
  // stmlib::OnePole with its coefficients and history within reach.
  struct Pole {
    float g;
    float gi;
    float state;

    void Init() {
      g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(0.01f);
      gi = stmlib::PositiveReciprocal(1.0f + g);
      state = 0.0f;
    }
    inline void set_f(float f) {
      g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f);
      gi = stmlib::PositiveReciprocal(1.0f + g);
    }
    inline float LowPass(float in) {
      const float lp = (g * in + state) * gi;
      state = g * (in - lp) + lp;
      return lp;
    }
  };

  float phase_[2];
  float drum_amplitude_;
  float snare_amplitude_;
  float fm_;
  float sustain_gain_;
  int hold_counter_;
  
  Pole drum_lp_;
  Pole snare_hp_;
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
