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
// Naive bass drum model (modulated oscillator with FM + envelope).
// Inadvertently 909-ish.

#ifndef PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_
#define PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class SyntheticBassDrum;

class SyntheticBassDrumClick {
 public:
  SyntheticBassDrumClick() { }
  ~SyntheticBassDrumClick() { }
  
  void Init() {
    lp_ = 0.0f;
    hp_ = 0.0f;
    state_1_ = 0.0f;
    state_2_ = 0.0f;
    filter_.Init();
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(5000.0f / kSampleRate, 2.0f);
  }

  // Svf low-pass step with the coefficients of filter_ and the state kept
  // here (same arithmetic as stmlib::Svf::Process<FILTER_MODE_LOW_PASS>).
  inline float FilterLowPass(float in) {
    const float g = filter_.g();
    const float r = filter_.r();
    const float h = filter_.h();
    float hp, bp, lp;
    hp = (in - r * state_1_ - g * state_1_ - state_2_) * h;
    bp = g * hp + state_1_;
    state_1_ = g * hp + bp;
    lp = g * bp + state_2_;
    state_2_ = g * bp + lp;
    return lp;
  }

  void SetRate2() {
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(10000.0f / kSampleRate, 2.0f);
  }

  void SetFullRate() {
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(5000.0f / kSampleRate, 2.0f);
  }
  
  float Process(float in) {
    SLOPE(lp_, in, 0.5f, 0.1f);
    ONE_POLE(hp_, lp_, 0.04f);
    return FilterLowPass(lp_ - hp_);
  }

  float ProcessRate2(float in) {
    SLOPE(lp_, in, 0.75f, 0.19f);
    ONE_POLE(hp_, lp_, 0.0784f);
    return FilterLowPass(lp_ - hp_);
  }
  
 private:
  friend class SyntheticBassDrum;
  float lp_;
  float hp_;
  float state_1_;
  float state_2_;
  stmlib::Svf filter_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrumClick);
};

class SyntheticBassDrumAttackNoise {
 public:
  SyntheticBassDrumAttackNoise() { }
  ~SyntheticBassDrumAttackNoise() { }
  
  void Init() {
    lp_ = 0.0f;
    hp_ = 0.0f;
  }
  
  template <bool local_random>
  float Render(uint32_t* local_random_state) {
    float sample = KitRandomFloat<local_random>(local_random_state);
    ONE_POLE(lp_, sample, 0.05f);
    ONE_POLE(hp_, lp_, 0.005f);
    return lp_ - hp_;
  }

  template <bool local_random>
  float RenderRate2(uint32_t* local_random_state) {
    const float sample = 0.5f * (
        KitRandomFloat<local_random>(local_random_state) +
        KitRandomFloat<local_random>(local_random_state));
    ONE_POLE(lp_, sample, 0.0975f);
    ONE_POLE(hp_, lp_, 0.009975f);
    return lp_ - hp_;
  }
  
 private:
  friend class SyntheticBassDrum;
  float lp_;
  float hp_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrumAttackNoise);
};

class SyntheticBassDrum {
 public:
  // The model storage is shared with other engines. Clear the transient
  // at construction, preserving the existing tail across an AUX resume.
  SyntheticBassDrum() : transient_env_(0.0f), transient_env_lp_(0.0f) { }
  ~SyntheticBassDrum() { }

  PLAITS_COLD_INIT_ATTR void Init() {
    phase_ = 0.0f;
    phase_noise_ = 0.0f;
    f0_ = 0.0f;
    fm_ = 0.0f;
    fm_lp_ = 0.0f;
    body_env_lp_ = 0.0f;
    body_env_ = 0.0f;
    body_env_pulse_width_ = 0;
    fm_pulse_width_ = 0;
    tone_lp_ = 0.0f;
    sustain_gain_ = 0.0f;
    rate2_previous_output_ = 0.0f;
    coefficient_cache_valid_ = false;
    
    click_.Init();
    noise_.Init();
  }

  // The pitch waits while a trigger holds the phase, then takes one call to
  // arrive.
  bool at_pitch(float f0) const {
    return __builtin_fabsf(f0_ - f0) <= 1.0e-6f * f0;
  }

  void SetFullRateFilter() { click_.SetFullRate(); }
  void SetRate2PreviousOutput(float value) { rate2_previous_output_ = value; }
  
  inline float DistortedSine(float phase, float phase_noise, float dirtiness) {
    phase += phase_noise * dirtiness;
    MAKE_INTEGRAL_FRACTIONAL(phase);
    phase = phase_fractional;
    float triangle = FiniteMin(phase, 1.0f - phase) * 4.0f - 1.0f;
    float sine = 2.0f * triangle / (1.0f + __builtin_fabsf(triangle));
    float clean_sine = Sine(phase + 0.75f);
    return sine + (1.0f - dirtiness) * (clean_sine - sine);
  }
  
  inline float TransistorVCA(float s, float gain) {
    s = (s - 0.6f) * gain;
    return 3.0f * s / (2.0f + __builtin_fabsf(s)) + gain * 0.3f;
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float dirtiness,
      float fm_envelope_amount,
      float fm_envelope_decay,
      float* out,
      size_t size) {
    RenderShared<false>(false, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size, nullptr);
  }

  void Render(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    RenderShared<true>(false, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
        local_random_state);
  }

  template <bool local_random>
  void RenderRate2(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    RenderShared<local_random>(true, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
        local_random_state);
  }

  // rate2 is a template parameter so the per-sample loop carries no
  // run-time rate tests; RenderShared dispatches.
  template <bool local_random>
  void RenderShared(
      bool rate2,
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    if (rate2) {
      RenderSharedImpl<local_random, true>(sustain, trigger, accent, f0, tone,
          decay, dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
          local_random_state);
    } else {
      RenderSharedImpl<local_random, false>(sustain, trigger, accent, f0, tone,
          decay, dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
          local_random_state);
    }
  }

  template <bool local_random, bool rate2>
  void RenderSharedImpl(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float dirtiness,
      float fm_envelope_amount,
      float fm_envelope_decay,
      float* out,
      size_t size,
      uint32_t* local_random_state) {
    // This shared kernel is not inlined, so the engine's constant does not
    // reach it; drop the unreachable sustain branch here (plaits_config.h).
    sustain = false;
    const size_t updates = rate2 ? (size >> 1) : size;
    if (!updates) return;

    PrepareCoefficients(tone, decay, fm_envelope_decay);
    const float fm_decay = cached_fm_coefficient_;
    const float fm_decay_rate2 = fm_decay * fm_decay;
    const float body_env_decay = cached_body_coefficient_;
    const float body_env_decay_rate2 = body_env_decay * body_env_decay;
    const float transient_env_decay = 1.0f - 1.0f / (0.005f * kSampleRate);
    const float transient_env_decay_rate2 =
        transient_env_decay * transient_env_decay;
    const float tone_f = FiniteMin(4.0f * f0 * cached_tone_ratio_, 1.0f);
    const float tone_f_rate2 = 1.0f - (1.0f - tone_f) * (1.0f - tone_f);
    const float transient_level = tone;
    dirtiness *= FiniteMax(1.0f - 8.0f * f0, 0.0f);
    decay *= decay;

    if (trigger) {
      fm_ = 1.0f;
      body_env_ = transient_env_ = 0.3f + 0.7f * accent;
      body_env_pulse_width_ = kSampleRate * 0.001f;
      fm_pulse_width_ = kSampleRate * 0.0013f;
    }

    const float gain_target = accent * decay;
    float gain_value = sustain_gain_;
    const float gain_increment = (gain_target - sustain_gain_) /
        static_cast<float>(updates);
    float f0_value = rate2 ? 2.0f * f0_ : f0_;
    const float f0_target = rate2 ? 2.0f * f0 : f0;
    const float f0_increment = (f0_target - f0_value) /
        static_cast<float>(updates);

    // All per-sample state lives in locals and is written back below. The
    // arithmetic and its order are those of the member version.
    float previous_output = rate2_previous_output_;
    float phase = phase_;
    float phase_noise = phase_noise_;
    float fm_state = fm_;
    float fm_lp = fm_lp_;
    float body_env = body_env_;
    float body_env_lp = body_env_lp_;
    float transient_env = transient_env_;
    float transient_env_lp = transient_env_lp_;
    float tone_lp = tone_lp_;
    int body_pulse_width = body_env_pulse_width_;
    int fm_pulse_width = fm_pulse_width_;
    uint32_t rng = local_random ? *local_random_state : 0u;
    float click_lp = click_.lp_;
    float click_hp = click_.hp_;
    float click_s1 = click_.state_1_;
    float click_s2 = click_.state_2_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Both rates have fixed click coefficients. Let R3 fold the
    // existing SVF calculation, with no per-block cache lookup.
    stmlib::Svf click_filter;
    click_filter.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
        (rate2 ? 10000.0f : 5000.0f) / kSampleRate, 2.0f);
#else
    if (rate2) click_.SetRate2(); else click_.SetFullRate();
    const stmlib::Svf& click_filter = click_.filter_;
#endif
    const float click_g = click_filter.g();
    const float click_r = click_filter.r();
    const float click_h = click_filter.h();
    float noise_lp = noise_.lp_;
    float noise_hp = noise_.hp_;

    auto render_update = [&](bool tail) __attribute__((always_inline)) {
      if (rate2) {
        const float random_a = KitRandomFloat<local_random>(&rng);
        const float random_b = KitRandomFloat<local_random>(&rng);
        const float phase_noise_input = 0.5f * (random_a + random_b) - 0.5f;
        ONE_POLE(phase_noise, phase_noise_input, 0.003996f);
      } else {
        ONE_POLE(phase_noise,
            KitRandomFloat<local_random>(&rng) - 0.5f, 0.002f);
      }

      float mix = 0.0f;
      if (rate2) f0_value += f0_increment;
      if (sustain) {
        if (!rate2) f0_value += f0_increment;
        phase += f0_value;
        if (phase >= 1.0f) {
          phase -= 1.0f;
        }
        const float body = DistortedSine(phase, phase_noise, dirtiness);
        gain_value += gain_increment;
        mix -= TransistorVCA(body, gain_value);
      } else {
        float phase_midpoint = phase;
        if (!tail && fm_pulse_width) {
          if (rate2) {
            fm_pulse_width = fm_pulse_width > 2 ? fm_pulse_width - 2 : 0;
          } else {
            --fm_pulse_width;
          }
          phase = phase_midpoint = 0.25f;
        } else {
          if (!rate2) f0_value += f0_increment;
          fm_state *= rate2 ? fm_decay_rate2 : fm_decay;
          const float fm = 1.0f + fm_envelope_amount * 3.5f * fm_lp;
          const float step = FiniteMin(f0_value * fm, rate2 ? 1.0f : 0.5f);
          phase_midpoint += rate2 ? 0.5f * step : step;
          if (phase_midpoint >= 1.0f) phase_midpoint -= 1.0f;
          phase += step;
          if (phase >= 1.0f) phase -= 1.0f;
        }

        if (!tail && body_pulse_width) {
          if (rate2) {
            body_pulse_width = body_pulse_width > 2 ? body_pulse_width - 2 : 0;
          } else {
            --body_pulse_width;
          }
        } else {
          body_env *= rate2 ? body_env_decay_rate2 : body_env_decay;
          transient_env *= rate2 ? transient_env_decay_rate2 : transient_env_decay;
        }

        const float envelope_lp_f = rate2 ? 0.19f : 0.1f;
        ONE_POLE(body_env_lp, body_env, envelope_lp_f);
        ONE_POLE(transient_env_lp, transient_env, envelope_lp_f);
        ONE_POLE(fm_lp, fm_state, envelope_lp_f);

        const float body = DistortedSine(phase_midpoint, phase_noise, dirtiness);
        const float click_in = (!tail && body_pulse_width) ? 0.0f : 1.0f;
        float click_out;
        float noise_out;
        if (rate2) {
          SLOPE(click_lp, click_in, 0.75f, 0.19f);
          ONE_POLE(click_hp, click_lp, 0.0784f);
        } else {
          SLOPE(click_lp, click_in, 0.5f, 0.1f);
          ONE_POLE(click_hp, click_lp, 0.04f);
        }
        {
          const float in = click_lp - click_hp;
          float hp, bp, lp;
          hp = (in - click_r * click_s1 - click_g * click_s1 - click_s2) * click_h;
          bp = click_g * hp + click_s1;
          click_s1 = click_g * hp + bp;
          lp = click_g * bp + click_s2;
          click_s2 = click_g * bp + lp;
          click_out = lp;
        }
        if (rate2) {
          const float sample = 0.5f * (
              KitRandomFloat<local_random>(&rng) +
              KitRandomFloat<local_random>(&rng));
          ONE_POLE(noise_lp, sample, 0.0975f);
          ONE_POLE(noise_hp, noise_lp, 0.009975f);
        } else {
          const float sample = KitRandomFloat<local_random>(&rng);
          ONE_POLE(noise_lp, sample, 0.05f);
          ONE_POLE(noise_hp, noise_lp, 0.005f);
        }
        noise_out = noise_lp - noise_hp;
        const float transient = click_out + noise_out;
        mix -= TransistorVCA(body, body_env_lp);
        mix -= transient * transient_env_lp * transient_level;
      }

      ONE_POLE(tone_lp, mix, rate2 ? tone_f_rate2 : tone_f);
      if (rate2) {
        const float current_output = tone_lp;
        *out++ = previous_output + 0.25f * (current_output - previous_output);
        *out++ = previous_output + 0.75f * (current_output - previous_output);
        previous_output = current_output;
      } else {
        *out++ = tone_lp;
      }
    };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (local_random && !sustain) {
#pragma clang fp reassociate(off)
      // Full rate uses one draw for phase and one for noise. The
      // half-rate kit uses a pair for each. Compose two KitRandomWord
      // steps modulo 2^32 to keep the two passes on the same sequence.
      // The transient pass leaves rng at the end of the block.
      constexpr uint32_t multiplier = 1664525u * 1664525u;
      constexpr uint32_t increment = 1013904223u * (1664525u + 1u);
      uint32_t phase_rng = rng;
      if (!rate2) KitRandomWord(&phase_rng);
      const size_t n = updates;
      const int width_step = rate2 ? 2 : 1;
      // Click and transient use the same pulse as the body. Carry a
      // separate counter so the body sees the original pulse width.
      int transient_width = body_pulse_width;
      float* wet = out;
      const float rg = click_r + click_g;
      const float gh = click_g * click_h;
      const bool settled = !body_pulse_width && click_lp == 1.0f &&
          click_hp + (rate2 ? 0.0784f : 0.04f) * (click_lp - click_hp) == click_hp;
      for (size_t j = 0; j < n; ++j) {
        if (!settled) {
          // The click uses the width after decrement. Its input rises
          // to one on the last held sample, before envelope decay starts.
          if (transient_width > width_step) {
            click_lp += (0.0f - click_lp) * (rate2 ? 0.19f : 0.1f);
          } else {
            click_lp += (1.0f - click_lp) * (rate2 ? 0.75f : 0.5f);
          }
          ONE_POLE(click_hp, click_lp, (rate2 ? 0.0784f : 0.04f));
        }
        const float d = gh * (click_lp - ((click_s2 + rg * click_s1) + click_hp));
        const float bp = d + click_s1;
        click_s1 = d + bp;
        const float click_out = click_g * bp + click_s2;
        click_s2 = click_g * bp + click_out;
        rng = rng * multiplier + increment;
        float sample;
        if (rate2) {
          const float a = static_cast<float>(KitRandomWord(&rng));
          const float b = static_cast<float>(KitRandomWord(&rng));
          sample = (a + b) * (0.5f / 4294967296.0f);
        } else {
          sample = static_cast<float>(rng) * (1.0f / 4294967296.0f);
        }
        ONE_POLE(noise_lp, sample, rate2 ? 0.0975f : 0.05f);
        ONE_POLE(noise_hp, noise_lp, rate2 ? 0.009975f : 0.005f);
        if (transient_width) {
          transient_width = std::max(0, transient_width - width_step);
        } else {
          transient_env *= rate2 ? transient_env_decay_rate2 : transient_env_decay;
        }
        ONE_POLE(transient_env_lp, transient_env, rate2 ? 0.19f : 0.1f);
        *wet = (transient_env_lp * transient_level) *
            (noise_hp - (noise_lp + click_out));
        wet += rate2 ? 2 : 1;
      }
      // The oscillator pass reads the transient at each output frame
      // (or first frame of a kit pair). Preserve R3's rounding order.
      const auto render_body = [&](bool pulse) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
        for (size_t j = 0; j < n; ++j) {
          float random;
          if (rate2) {
            const float a = static_cast<float>(KitRandomWord(&phase_rng));
            const float b = static_cast<float>(KitRandomWord(&phase_rng));
            random = (a + b) * (0.5f / 4294967296.0f);
          } else {
            random = static_cast<float>(phase_rng) * (1.0f / 4294967296.0f);
          }
          phase_rng = phase_rng * multiplier + increment;
          phase_noise += ((-0.5f - phase_noise) + random) *
              (rate2 ? 0.003996f : 0.002f);
          // The kit ramp advances through the held pulse. Full rate
          // starts its ramp on the first free-running sample.
          if (rate2) f0_value += f0_increment;
          float midpoint;
          if (pulse && fm_pulse_width) {
            fm_pulse_width = std::max(0, fm_pulse_width - width_step);
            midpoint = phase = 0.25f;
          } else {
            if (!rate2) f0_value += f0_increment;
            fm_state *= rate2 ? fm_decay_rate2 : fm_decay;
            const float fm = 1.0f + (fm_envelope_amount * 3.5f) * fm_lp;
            const float step = FiniteMin(f0_value * fm, rate2 ? 1.0f : 0.5f);
            midpoint = phase + (rate2 ? 0.5f * step : step);
            if (midpoint >= 1.0f) midpoint -= 1.0f;
            phase += step;
            if (phase >= 1.0f) phase -= 1.0f;
          }
          ONE_POLE(fm_lp, fm_state, rate2 ? 0.19f : 0.1f);
          if (pulse && body_pulse_width) {
            body_pulse_width = std::max(0, body_pulse_width - width_step);
          } else {
            body_env *= rate2 ? body_env_decay_rate2 : body_env_decay;
          }
          ONE_POLE(body_env_lp, body_env, rate2 ? 0.19f : 0.1f);
          float ph = midpoint + phase_noise * dirtiness;
          if (ph >= 1.0f) ph -= 1.0f;
          // For ph in [0.5, 1], 1 - ph is exact. Scaling it by
          // four and subtracting one rounds just like 3 - 4 * ph.
          const float triangle = FiniteMin(ph, 1.0f - ph) * 4.0f - 1.0f;
          const float sine = (triangle + triangle) /
              (1.0f + __builtin_fabsf(triangle));
          const float cell = (ph + 0.75f) * kSineLUTSize;
          MAKE_INTEGRAL_FRACTIONAL(cell);
          const int index = cell_integral & ((1 << kSineLUTBits) - 1);
          const float l = lut_sine[index];
          const float interp = (l - sine) +
              (lut_sine[index + 1] - l) * cell_fractional;
          const float value = ((sine - 0.6f) +
              (1.0f - dirtiness) * interp) * body_env_lp;
          const float body = -3.0f * value / (2.0f + __builtin_fabsf(value));
          const float base = -0.3f * body_env_lp - tone_lp;
          tone_lp += (rate2 ? tone_f_rate2 : tone_f) * ((base + *out) + body);
          if (rate2) {
            *out++ = previous_output + 0.25f * (tone_lp - previous_output);
            *out++ = previous_output + 0.75f * (tone_lp - previous_output);
            previous_output = tone_lp;
          } else {
            *out++ = tone_lp;
          }
        }
      };
      if (fm_pulse_width || body_pulse_width) render_body(true);
      else render_body(false);
    } else
#endif
    {
      size_t i = 0;
      // Trigger pulses (about 1 ms) first, then the pulse-free tail.
      for (; i < updates && (fm_pulse_width || body_pulse_width); ++i) {
        render_update(false);
      }
      for (; i < updates; ++i) {
        render_update(true);
      }
    }
    phase_ = phase;
    phase_noise_ = phase_noise;
    fm_ = fm_state;
    fm_lp_ = fm_lp;
    body_env_ = body_env;
    body_env_lp_ = body_env_lp;
    transient_env_ = transient_env;
    transient_env_lp_ = transient_env_lp;
    tone_lp_ = tone_lp;
    body_env_pulse_width_ = body_pulse_width;
    fm_pulse_width_ = fm_pulse_width;
    if (local_random) *local_random_state = rng;
    click_.lp_ = click_lp;
    click_.hp_ = click_hp;
    click_.state_1_ = click_s1;
    click_.state_2_ = click_s2;
    noise_.lp_ = noise_lp;
    noise_.hp_ = noise_hp;
    sustain_gain_ = gain_value;
    f0_ = rate2 ? f0 : f0_value;
    rate2_previous_output_ = rate2 ? previous_output : rate2_previous_output_;
  }


 private:
  float f0_;
  float phase_;
  float phase_noise_;

  float fm_;
  float fm_lp_;
  float body_env_;
  float body_env_lp_;
  float transient_env_;
  float transient_env_lp_;
  
  float sustain_gain_;
  float rate2_previous_output_;
  
  float tone_lp_;
  
  SyntheticBassDrumClick click_;
  SyntheticBassDrumAttackNoise noise_;

  // These are the only expensive control calculations. Both rates
  // use the same base coefficients, including on odd kit slices.
  __attribute__((noinline)) void PrepareCoefficients(
      float tone, float decay, float fm_decay) {
    if (!coefficient_cache_valid_ || cached_decay_ != decay ||
        cached_tone_ != tone) {
      cached_decay_ = decay;
      cached_tone_ = tone;
      decay *= decay;
      {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // The original ratio cache rounded the product of the two
        // pitch tables before applying the decay scale.
#pragma clang fp reassociate(off)
#endif
        cached_body_coefficient_ = 1.0f - 1.0f / (0.02f * kSampleRate) *
            stmlib::SemitonesToRatio(-decay * 60.0f);
      }
      cached_tone_ratio_ = stmlib::SemitonesToRatio(tone * 108.0f);
    }
    if (!coefficient_cache_valid_ || cached_fm_decay_ != fm_decay) {
      cached_fm_decay_ = fm_decay;
      fm_decay *= fm_decay;
      cached_fm_coefficient_ = 1.0f - 1.0f /
          (0.008f * (1.0f + fm_decay * 4.0f) * kSampleRate);
    }
    coefficient_cache_valid_ = true;
  }

  float cached_decay_;
  float cached_body_coefficient_;
  float cached_tone_;
  float cached_tone_ratio_;
  float cached_fm_decay_;
  float cached_fm_coefficient_;
  bool coefficient_cache_valid_;

  int body_env_pulse_width_;
  int fm_pulse_width_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_
