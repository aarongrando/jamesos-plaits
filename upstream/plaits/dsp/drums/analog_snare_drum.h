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
// 808 snare drum model, revisited.

#ifndef PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_
#define PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/noise/random_blocks.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class AnalogSnareDrum {
 public:
  AnalogSnareDrum() { }
  ~AnalogSnareDrum() { }

  static const int kNumModes = 5;
  static const int kFirstUpperMode = 2;

  PLAITS_COLD_INIT_ATTR void Init() {
    pulse_remaining_samples_ = 0;
    pulse_ = 0.0f;
    pulse_height_ = 0.0f;
    pulse_lp_ = 0.0f;
    noise_envelope_ = 0.0f;
    sustain_gain_ = 0.0f;
    filter_key_valid_ = false;
    muted_frames_ = 0;
    decay_coefficients_cached_ = false;

    for (int i = 0; i < kNumModes; ++i) {
      resonator_[i].Init();
      oscillator_[i].Init();
    }
    noise_filter_.Init();
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size) {
    if (sustain) RenderImpl<true, false>(trigger, accent, f0, tone, decay, snappy, out, size, nullptr);
    else RenderImpl<false, false>(trigger, accent, f0, tone, decay, snappy, out, size, nullptr);
  }

  void Render(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float snappy, float* PLAITS_RENDER_OUT_RESTRICT out, size_t size,
      uint32_t* local_random_state) {
    if (sustain) RenderImpl<true, true>(trigger, accent, f0, tone, decay, snappy, out, size, local_random_state);
    else RenderImpl<false, true>(trigger, accent, f0, tone, decay, snappy, out, size, local_random_state);
  }

  template <bool sustain, bool local_random, bool keep_sustain = true>
  void RenderImpl(
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size,
      uint32_t* local_random_state,
      bool in_blocks = false) {
    const float decay_xt = decay * (1.0f + decay * (decay - 1.0f));
    const int kTriggerPulseDuration = 1.0e-3f * kSampleRate;
    const float kPulseDecayTime = 0.1e-3f * kSampleRate;
    uint32_t decay_bits, previous_decay_bits = 0;
    __builtin_memcpy(&decay_bits, &decay, sizeof(decay_bits));
    if (decay_coefficients_cached_) {
      __builtin_memcpy(&previous_decay_bits, &cached_decay_, sizeof(previous_decay_bits));
    }
    const bool same_decay = decay_coefficients_cached_ &&
        decay == cached_decay_ && decay_bits == previous_decay_bits;
    if (!decay_coefficients_cached_ || cached_decay_ != decay ||
        cached_snappy_ != snappy) {
      cached_decay_ = decay;
      cached_snappy_ = snappy;
      cached_q_ratio_ = stmlib::SemitonesToRatio(decay_xt * 84.0f);
      cached_noise_decay_ratio_ = stmlib::SemitonesToRatio(
          -decay * (50.0f + snappy * 10.0f));
      decay_coefficients_cached_ = true;
    }
    const float q = 2000.0f * cached_q_ratio_;
    const float noise_decay_ratio = cached_noise_decay_ratio_;
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
    const float noise_envelope_decay = 1.0f - 0.00234205924f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100
    /* Reference rate: the official Mutable Instruments constant. */
    const float noise_envelope_decay = 1.0f - 0.0017f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
    const float noise_envelope_decay = 1.0f - 0.0015619829f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
    const float noise_envelope_decay = 1.0f - 0.0019520973f *
        noise_decay_ratio;
#else
#error "Snare noise decay has no rate calibration for this source rate"
#endif
    float exciter_leak;
    {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      exciter_leak = snappy * (2.0f - snappy) * 0.1f;
    }
    
    snappy = snappy * 1.1f - 0.05f;
    snappy = FiniteClamp(snappy, 0.0f, 1.0f);
    
    if (trigger) {
      pulse_remaining_samples_ = kTriggerPulseDuration;
      pulse_height_ = 3.0f + 7.0f * accent;
      noise_envelope_ = 2.0f;
    }
    
    static const float kModeFrequencies[kNumModes] = {
        1.00f,
        2.00f,
        3.18f,
        4.16f,
        5.62f};
    
    float f[kNumModes];
    float gain[kNumModes];
    
    // These private filters all use the same block key. Check it once
    // and bypass the individual caches when refreshing coefficients.
    uint32_t f0_bits;
    __builtin_memcpy(&f0_bits, &f0, sizeof(f0_bits));
    const bool filters_changed = !filter_key_valid_ ||
        filter_f0_bits_ != f0_bits || !same_decay;
    // The upper modes have no gain with a low TONE. Once the pulse is over
    // they are left alone until something changes for them.
    const bool muted = !sustain && tone <= 0.666667f;
    if (muted_frames_ && (filters_changed || trigger || !muted)) {
      for (int i = kFirstUpperMode; i < kNumModes; ++i) {
        resonator_[i].RingFor(muted_frames_);
      }
      muted_frames_ = 0;
    }
    if (sustain || filters_changed) {
      // Share the coefficient calculation across modes on a cache miss.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
      for (int i = 0; i < kNumModes; ++i) {
        f[i] = FiniteMin(f0 * kModeFrequencies[i], 0.499f);
        if (filters_changed) {
          resonator_[i].set_f_q_uncached<stmlib::FREQUENCY_FAST>(
              f[i],
              1.0f + f[i] * (i == 0 ? q : q * 0.25f));
        }
      }
    }

    if (tone < 0.666667f) {
      // 808-style (2 modes)
      tone *= 1.5f;
      gain[0] = 1.5f + (1.0f - tone) * (1.0f - tone) * 4.5f;
      gain[1] = 2.0f * tone + 0.15f;
      std::fill(&gain[2], &gain[kNumModes], 0.0f);
    } else {
      // What the 808 could have been if there were extra modes!
      tone = (tone - 0.666667f) * 3.0f;
      gain[0] = 1.5f - tone * 0.5f;
      gain[1] = 2.15f - tone * 0.7f;
      for (int i = 2; i < kNumModes; ++i) {
        gain[i] = tone;
        tone *= tone;
      }
    }

    if (filters_changed) {
      float f_noise = f0 * 16.0f;
      CONSTRAIN(f_noise, 0.0f, 0.499f);
      noise_filter_.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
          f_noise, 1.0f + f_noise * 1.5f);
      filter_f0_bits_ = f0_bits;
      filter_key_valid_ = true;
    }
        
    
    stmlib::ParameterInterpolator sustain_gain(
        &sustain_gain_,
        accent * decay,
        size);
    
    const auto next_pulse = [&]() {
      // Q45 / Q46
      float pulse = 0.0f;
      if (pulse_remaining_samples_) {
        --pulse_remaining_samples_;
        pulse = pulse_remaining_samples_ ? pulse_height_ : pulse_height_ - 1.0f;
        pulse_ = pulse;
      } else {
        pulse_ *= 1.0f - 1.0f / kPulseDecayTime;
        pulse = pulse_;
      }

      // R189 / C57 / R190 + C58 / C59 / R197 / R196 / IC14
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
      ONE_POLE(pulse_lp_, pulse, 0.85199170f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100
      /* Reference rate: the official Mutable Instruments constant. */
      ONE_POLE(pulse_lp_, pulse, 0.75f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
      ONE_POLE(pulse_lp_, pulse, 0.72019377f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
      ONE_POLE(pulse_lp_, pulse, 0.79649657f);
#else
#error "Snare pulse low-pass has no rate calibration for this source rate"
#endif
      return pulse;
    };
    const auto next_noise = [&](float& envelope, float sustain_gain_value) {
      // C56 / R194 / Q48 / C54 / R188 / D54
      float noise = 2.0f * KitRandomFloat<local_random>(local_random_state) - 1.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // The random sample is finite. Its sign bit selects the silent
      // half of the rectifier without another floating-point comparison.
      int32_t bits;
      __builtin_memcpy(&bits, &noise, sizeof(bits));
      if (bits < 0) bits = 0;
      __builtin_memcpy(&noise, &bits, sizeof(bits));
#else
      if (noise < 0.0f) noise = 0.0f;
#endif
      envelope *= noise_envelope_decay;
      noise *= (sustain ? sustain_gain_value : envelope) * snappy * 2.0f;
      return noise;
    };
    const auto mix = [&](float shell, float sustain_gain_value) {
      shell = stmlib::SoftClip(shell);
      float noise = next_noise(noise_envelope_, sustain_gain_value);
      // C66 / R201 / C67 / R202 / R203 / Q49
      noise = noise_filter_.Process<stmlib::FILTER_MODE_BAND_PASS>(noise);
      
      // IC13
      *out++ = noise + shell * (1.0f - snappy);
    };

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Process one resonator at a time. The four upper modes share a
    // pulse train. Accumulate in the original mode order before clipping.
    if (!sustain) {
      while (size) {
        // Bound the excitation scratch on the audio thread's stack.
        constexpr size_t kExcitationSize = 4 * kBlockSize;
        static_assert(kExcitationSize == 48, "snare excitation scratch");
        float excitation[kExcitationSize];
        // With no pulse pending, equal pulse and low-pass states stay
        // equal once the pulse decay itself has reached a fixed point.
        // If the larger 0.026 drive rounds to zero, so does 0.006.
        // All five modes still ring, even when their gain is zero.
        const bool settled = !pulse_remaining_samples_ && pulse_ == pulse_lp_ &&
            pulse_ * (1.0f - 1.0f / kPulseDecayTime) == pulse_ &&
            0.026f * pulse_ == 0.0f;
        // A settled pulse needs no excitation scratch. Let the resonators
        // ring for the entire remaining run without saving between chunks.
        const size_t n = settled ? size : std::min(size, kExcitationSize);
        stmlib::Svf::BandPass fundamental(resonator_[0]);
        if (settled) {
          const auto ring = [&](size_t frames) __attribute__((always_inline)) {
            for (size_t j = 0; j < frames; ++j) {
              if (keep_sustain) sustain_gain.Next();
              out[j] = gain[0] * fundamental.Ring();
            }
          };
          size_t left = n;
          float* const start = out;
          for (; left >= 6; left -= 6, out += 6) ring(6);
          if (__builtin_expect(left != 0, 0)) ring(left);
          out = start;
        } else {
          for (size_t j = 0; j < n; ++j) {
            const float pulse = next_pulse();
            if (keep_sustain) sustain_gain.Next();
            const float x = (pulse - pulse_lp_) + 0.006f * pulse;
            out[j] = gain[0] * (fundamental.Next(x) + x * exciter_leak);
            excitation[j] = 0.026f * pulse;
          }
        }
        fundamental.Save(resonator_[0]);
        for (int i = 1; i < kNumModes; ++i) {
          if (i == kFirstUpperMode && muted && settled) {
            muted_frames_ += n;
            break;
          }
          resonator_[i].AccumulateBandPass(
              settled ? nullptr : excitation, out, n, gain[i], exciter_leak);
        }
        stmlib::Svf::BandPass band(noise_filter_);
        float env = noise_envelope_;
        uint32_t rng = local_random ? *local_random_state : 0;
        // Keep the R3 product of decay and doubled gain separate from
        // the envelope update, which still occurs on every draw.
        const float scale = noise_envelope_decay * (snappy + snappy);
        for (size_t left = n; left; ) {
        const size_t frames = in_blocks ? kBlockSize : left;
        left -= frames;
        for (size_t j = 0; j < frames; ++j) {
          // Both rails have the same threshold. Keep the in-range
          // path straight through the original soft-limit curve.
          const float value = *out;
          const float shell = __builtin_expect(__builtin_fabsf(value) > 3.0f, 0)
              ? __builtin_copysignf(1.0f, value)
              : stmlib::SoftLimit(value);
          float x;
          if (local_random) {
#pragma clang fp reassociate(off)
            const uint32_t word = KitRandomWord(&rng);
            // A draw from the lower half becomes nonpositive after
            // conversion and scaling, so only the filter tail is heard.
            const float noise =
                static_cast<float>(word) * (1.0f / 2147483648.0f) - 1.0f;
            x = word < 0x80000000u
                ? band.Ring()
                : band.Next((env * scale) * noise);
            env *= noise_envelope_decay;
          } else {
            x = band.Next(next_noise(env, 0.0f));
          }
          *out++ = x + shell * (1.0f - snappy);
        }
        // The other blocks are the synthetic snare's.
        if (in_blocks) rng = SkipRandomBlock(rng);
        }
        if (local_random) *local_random_state = rng;
        band.Save(noise_filter_);
        noise_envelope_ = env;
        size -= n;
      }
      return;
    }
#endif
    const bool resting = muted && !pulse_remaining_samples_ &&
        __builtin_fabsf(pulse_) < 1.0e-30f;
    if (resting) muted_frames_ += size;
    while (size--) {
      const float pulse = next_pulse();
      const float sustain_gain_value = sustain_gain.Next();
      float shell = 0.0f;
      for (int i = 0; i < (resting ? kFirstUpperMode : kNumModes); ++i) {
        float excitation = i == 0
            ? (pulse - pulse_lp_) + 0.006f * pulse
            : 0.026f * pulse;
        shell += gain[i] * (sustain
            ? oscillator_[i].Next(f[i]) * sustain_gain_value * 0.25f
            : resonator_[i].Process<stmlib::FILTER_MODE_BAND_PASS>(
                  excitation) + excitation * exciter_leak);
      }
      mix(shell, sustain_gain_value);
      if (in_blocks && size % kBlockSize == 0) {
        *local_random_state = SkipRandomBlock(*local_random_state);
      }
    }
  }

 private:
  int pulse_remaining_samples_;
  float pulse_;
  float pulse_height_;
  float pulse_lp_;
  float noise_envelope_;
  float sustain_gain_;
  uint32_t filter_f0_bits_;
  uint32_t muted_frames_;
  float cached_decay_;
  float cached_snappy_;
  float cached_q_ratio_;
  float cached_noise_decay_ratio_;
  bool decay_coefficients_cached_;
  bool filter_key_valid_;
  
  stmlib::Svf resonator_[kNumModes];
  stmlib::Svf noise_filter_;

  // Replace the resonators in "free running" (sustain) mode.
  SineOscillator oscillator_[kNumModes];
  
  DISALLOW_COPY_AND_ASSIGN(AnalogSnareDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_
