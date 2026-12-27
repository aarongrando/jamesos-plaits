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
// 808 bass drum model, revisited.

#ifndef PLAITS_DSP_DRUMS_ANALOG_BASS_DRUM_H_
#define PLAITS_DSP_DRUMS_ANALOG_BASS_DRUM_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

/* Device-only placement of the call-free kick render loop in RAM code. Its
 * callers stay in XIP flash, beyond direct-call range of RAM, so Render()
 * reaches the RAM copy through a volatile member-function pointer. */
#ifndef FM1_PLAITS_KICK_RAM
#define FM1_PLAITS_KICK_RAM 1
#endif
#if FM1_PLAITS_KICK_RAM && defined(FM1_DEVICE)
#define FM1_PLAITS_KICK_RAM_ACTIVE 1
#define FM1_PLAITS_KICK_RAM_CODE \
  __attribute__((section(".ram_audio.plaits_drums"), noinline))
#else
#define FM1_PLAITS_KICK_RAM_ACTIVE 0
#endif

namespace plaits {

class AnalogBassDrum {
 public:
  AnalogBassDrum() { }
  ~AnalogBassDrum() { }

  void Init() {
    pulse_remaining_samples_ = 0;
    fm_pulse_remaining_samples_ = 0;
    pulse_ = 0.0f;
    pulse_height_ = 0.0f;
    pulse_lp_ = 0.0f;
    fm_pulse_lp_ = 0.0f;
    retrig_pulse_ = 0.0f;
    lp_out_ = 0.0f;
    tone_lp_ = 0.0f;
    sustain_gain_ = 0.0f;
    coefficient_cache_valid_ = false;

    res_state_1_ = 0.0f;
    res_state_2_ = 0.0f;
    oscillator_.Init();
  }
  
  inline float Diode(float x) {
    if (x >= 0.0f) {
      return x;
    } else {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
      return 1.4f * x / (1.0f - (x + x));
#else
      x *= 2.0f;
      return 0.7f * x / (1.0f + __builtin_fabsf(x));
#endif
    }
  }
  
  // Per-call setup that touches only the object: the coefficient cache and
  // the trigger. With the RAM loop this runs in the flash caller (before the
  // call into RAM), so the RAM copy of the loop does not carry it.
  inline void PrepareRender(bool trigger, float accent, float tone, float decay) {
    const int kTriggerPulseDuration = 1.0e-3f * kSampleRate;
    const int kFMPulseDuration = 6.0e-3f * kSampleRate;
    if (!coefficient_cache_valid_ || cached_decay_ != decay ||
        cached_tone_ != tone) {
      cached_decay_ = decay;
      cached_decay_ratio_ = stmlib::SemitonesToRatio(decay * 80.0f);
      cached_tone_ = tone;
      cached_tone_ratio_ = stmlib::SemitonesToRatio(tone * 108.0f);
      coefficient_cache_valid_ = true;
    }
    if (trigger) {
      pulse_remaining_samples_ = kTriggerPulseDuration;
      fm_pulse_remaining_samples_ = kFMPulseDuration;
      pulse_height_ = 3.0f + 7.0f * accent;
      lp_out_ = 0.0f;
    }
  }

#if FM1_PLAITS_KICK_RAM_ACTIVE
  // The FM pulse always ends last. Once the three states have reached
  // fixed points of their respective updates, they stay there until the
  // next trigger. Check the actual updates, including subnormal tails.
  inline bool PulsesSettled() const {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    const float decay = 1.0f - 1.0f / (0.2e-3f * kSampleRate);
    const float k = 1.0f / (0.1e-3f * kSampleRate);
    return !fm_pulse_remaining_samples_ && pulse_ * decay == pulse_ &&
        pulse_lp_ + k * (pulse_ - pulse_lp_) == pulse_lp_ &&
        fm_pulse_lp_ + k * (0.0f - fm_pulse_lp_) == fm_pulse_lp_;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // With stationary pulse filters, the only modulation left is feedback
  // from the resonator. Without feedback the pitch can become constant
  // sooner, while the excitation and FM pulse continue to decay.
  template <bool feedback>
  __attribute__((noinline)) void RenderTail(
      bool settled, float fixed_pulse, float f0, float tone, float q,
      float self_fm_amount, float* out, size_t size) {
    const float tone_f = FiniteMin(4.0f * f0 * cached_tone_ratio_, 1.0f);
    const float leak = 0.08f * (tone + 0.25f);
    float scale = 0.001f / f0;
    const float negative_scale = -scale;
    float decay = 1.0f - 1.0f / (0.2e-3f * kSampleRate);
    float k = 1.0f / (0.1e-3f * kSampleRate);
    float retrig_decay = 1.0f - 1.0f / (0.05f * kSampleRate);
    float retrig_gain = 0.2f, pulse_leak = 0.044f;
    float one = 1.0f, half = 0.5f, diode_gain = 1.4f * 0.5f;
    float lp_gain = 10.0f, punch_offset = 0.7f, punch_gain = 0.08f;
    float f_max = 0.4f, tan_a = 3.736e-01f * M_PI_POW_3, tan_b = M_PI_F;
    if (feedback) {
      KeepValue(scale, retrig_decay, retrig_gain, one, diode_gain, lp_gain,
          punch_offset, punch_gain, f_max, tan_b);
    } else {
      KeepValue(scale, retrig_decay, retrig_gain, one, half, diode_gain);
      KeepValue(decay, k, pulse_leak);
    }
    // Both terms of the diode's quotient are halved. That is exact here, as
    // the argument is zero or at least 2^-25. The pulse decays through the
    // subnormal range and needs Diode itself.
    const auto punch_diode = [&](float x) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      if (__builtin_expect(x >= 0.0f, 0)) return x;
      return diode_gain * x / (half - x);
    };
    float g, r, h;
    const auto tune = [&](float frequency) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      const float f = FiniteMin(frequency, f_max);
      g = f * (tan_b + tan_a * f * f);
      r = one / (one + q * f);
      h = one / (one + r * g + g * g);
    };
    if (!feedback) tune(f0);
    float p = pulse_, pl = pulse_lp_, fm = fm_pulse_lp_;
    float retrig = retrig_pulse_;
    float lp = lp_out_;
    float low = tone_lp_;
    float s1 = res_state_1_, s2 = res_state_2_;
    const auto step = [&](bool quiet) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      float pulse = fixed_pulse;
      if (feedback) {
        const float punch = punch_offset + punch_diode(lp_gain * lp - one);
        tune(f0 * (one + punch * punch_gain * self_fm_amount));
      }
      if (!settled) {
        p *= decay;
        pl += k * (p - pl);
        fm += k * (0.0f - fm);
        pulse = Diode((p - pl) + p * pulse_leak);
      }
      retrig *= retrig_decay;
      float in = quiet ? (retrig * retrig_gain) * negative_scale
                       : (pulse - retrig * retrig_gain) * scale;
      float rs = r * s1;
      float gs = g * s1;
      in -= rs;
      in -= gs;
      in -= s2;
      in *= h;
      in *= g;
      float bp = in + s1;
      s1 = in + bp;
      float gb = g * bp;
      lp = gb + s2;
      s2 = gb + lp;
      float t = quiet ? bp : pulse * leak + bp;
      t -= low;
      t *= tone_f;
      low += t;
      *out++ = low;
    };
    // Without feedback the loop is short-lived. Keep only one copy of it.
    // A settled pulse is zero or subnormal. It rounds away against the
    // retrigger pulse, and usually its leakage is exactly zero.
    if (feedback && settled && fixed_pulse * leak == 0.0f &&
        __builtin_fabsf(retrig) > 1.0e-15f) {
      for (size_t n = size >> 1; n; --n) {
        step(true);
        step(true);
      }
      size &= 1;
    }
    while (__builtin_expect(size != 0, !feedback)) {
      step(false);
      --size;
    }
    pulse_ = p;
    pulse_lp_ = pl;
    fm_pulse_lp_ = fm;
    retrig_pulse_ = retrig;
    lp_out_ = lp;
    tone_lp_ = low;
    res_state_1_ = s1;
    res_state_2_ = s2;
  }
#endif

  typedef void (AnalogBassDrum::*RenderRamFn)(
      bool, bool, float, float, float, float, float, float, float*, size_t);

  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float attack_fm_amount,
      float self_fm_amount,
      float* out,
      size_t size) {
    PrepareRender(trigger, accent, tone, decay);
    const bool settled = PulsesSettled();
    const float fixed_pulse = settled
        ? Diode((pulse_ - pulse_lp_) + pulse_ * 0.044f) : 0.0f;
    const float q = 1500.0f * cached_decay_ratio_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // At most 1.7e-8 is added to 1 here, below half a binary32 ulp.
    // The FM envelope only decreases after the pulse ends.
    if (!fm_pulse_remaining_samples_ && fm_pulse_lp_ < 1.0e-8f) {
      if (self_fm_amount == 0.0f) {
        RenderTail<false>(settled, fixed_pulse, f0, tone, q, 0.0f, out, size);
      } else {
        RenderTail<true>(settled, fixed_pulse, f0, tone, q, self_fm_amount,
                         out, size);
      }
      return;
    }
#endif
    RenderRamFn volatile render = &AnalogBassDrum::RenderRam;
    const RenderRamFn render_fn = render;
    (this->*render_fn)(sustain, settled, fixed_pulse, f0, tone, q,
                       attack_fm_amount, self_fm_amount, out, size);
  }

  // Keep the RAM callback signature. This engine never sustains, and
  // the flash caller has already applied the trigger, accent and decay.
  FM1_PLAITS_KICK_RAM_CODE void RenderRam(
      bool sustain,
      bool settled,
      float fixed_pulse,
      float f0,
      float tone,
      float q,
#else
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
#endif
      float attack_fm_amount,
      float self_fm_amount,
      float* out,
      size_t size) {
#if !FM1_PLAITS_KICK_RAM_ACTIVE
    const bool settled = false;
    const float fixed_pulse = 0.0f;
#elif defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Only moving pulses reach this callback. Keep its RAM ABI.
    settled = false;
#endif
    const float kPulseDecayTime = 0.2e-3f * kSampleRate;
    const float kPulseFilterTime = 0.1e-3f * kSampleRate;
    const float kRetrigPulseDuration = 0.05f * kSampleRate;
    
    const float scale = 0.001f / f0;
#if !FM1_PLAITS_KICK_RAM_ACTIVE
    PrepareRender(trigger, accent, tone, decay);
    const float q = 1500.0f * cached_decay_ratio_;
#endif
    const float tone_ratio = cached_tone_ratio_;
    const float tone_f = FiniteMin(
        4.0f * f0 * tone_ratio,
        1.0f);
    const float exciter_leak = 0.08f * (tone + 0.25f);

    // Keep the per-sample state in locals and write it back after the
    // loop. The arithmetic is the same as the member version, in the same
    // order. The resonator is an Svf whose coefficients are computed per
    // sample. The two trigger pulse counters stay
    // in the object: they are only touched during the first samples after a
    // trigger, which take a rarely used branch.
    float pulse_decay = 1.0f - 1.0f / kPulseDecayTime;
    float retrig_decay = 1.0f - 1.0f / kRetrigPulseDuration;
    float pulse_f = 1.0f / kPulseFilterTime;
    float retrig_gain = 0.2f, pulse_leak = 0.044f, attack_gain = 1.7f;
    float one = 1.0f, f_max = 0.4f;
    // The coefficients of OnePole::tan<FREQUENCY_DIRTY>.
    float tan_a = 3.736e-01f * M_PI_POW_3, tan_b = M_PI_F;
    const float pulse_height = pulse_height_;
    float pulse_state = pulse_;
    float pulse_lp = pulse_lp_;
    float fm_pulse_lp = fm_pulse_lp_;
    float retrig_pulse = retrig_pulse_;
    float lp_out = lp_out_;
    float tone_lp = tone_lp_;
    float s1 = res_state_1_;
    float s2 = res_state_2_;
    
#if FM1_PLAITS_KICK_RAM_ACTIVE && \
    defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    KeepValue(one, pulse_f);
#endif
    while (size--) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      // Q39 / Q40, Q41 / Q42
      float pulse;
      if (settled) {
        pulse = fixed_pulse;
        retrig_pulse *= retrig_decay;
      } else {
        float fm_pulse = 0.0f;
        if (__builtin_expect(
                (pulse_remaining_samples_ | fm_pulse_remaining_samples_) != 0, 0)) {
          if (pulse_remaining_samples_) {
            --pulse_remaining_samples_;
            pulse = pulse_remaining_samples_ ? pulse_height : pulse_height - 1.0f;
            pulse_state = pulse;
          } else {
            pulse_state *= pulse_decay;
            pulse = pulse_state;
          }
          if (fm_pulse_remaining_samples_) {
            --fm_pulse_remaining_samples_;
            fm_pulse = 1.0f;
            // C39 / C52
            retrig_pulse = fm_pulse_remaining_samples_ ? 0.0f : -0.8f;
          } else {
            retrig_pulse *= retrig_decay;
          }
        } else {
          pulse_state *= pulse_decay;
          pulse = pulse_state;
          // C39 / R161
          retrig_pulse *= retrig_decay;
        }
        // C40 / R163 / R162 / D83
        ONE_POLE(pulse_lp, pulse, pulse_f);
        pulse = Diode((pulse - pulse_lp) + pulse * pulse_leak);
        ONE_POLE(fm_pulse_lp, fm_pulse, pulse_f);
      }
      // Q43 and R170 leakage
      const float punch = self_fm_amount == 0.0f
          ? 0.0f : 0.7f + Diode(10.0f * lp_out - 1.0f);

      // Q43 / R165
      float attack_fm = fm_pulse_lp * attack_gain * attack_fm_amount;
      float self_fm = punch * 0.08f * self_fm_amount;
      float f = f0 * (one + attack_fm + self_fm);
      // Both FM contributions are nonnegative for the engine controls.
      f = FiniteMin(f, f_max);

      float resonator_out;
      {
        // Approximate reciprocals accumulate pitch error in the feedback loop.
        const float resonance = one + q * f;
        const float g = f * (tan_b + tan_a * f * f);
        const float r = one / resonance;
        const float h = one / (one + r * g + g * g);
        // Svf::Process<FILTER_MODE_BAND_PASS, FILTER_MODE_LOW_PASS>
        const float in = (pulse - retrig_pulse * retrig_gain) * scale;
        const float hp = (in - r * s1 - g * s1 - s2) * h;
        const float bp = g * hp + s1;
        s1 = g * hp + bp;
        const float lp = g * bp + s2;
        s2 = g * bp + lp;
        resonator_out = bp;
        lp_out = lp;
      }
      
      ONE_POLE(tone_lp, pulse * exciter_leak + resonator_out, tone_f);
      
      *out++ = tone_lp;
    }
    pulse_ = pulse_state;
    pulse_lp_ = pulse_lp;
    fm_pulse_lp_ = fm_pulse_lp;
    retrig_pulse_ = retrig_pulse;
    lp_out_ = lp_out;
    tone_lp_ = tone_lp;
    res_state_1_ = s1;
    res_state_2_ = s2;
  }

  // What a kick carries from one render to the next. The coefficients are
  // recomputed by the next render, and the sustain state is never used.
  struct SavedState {
    int32_t pulse_remaining_samples;
    int32_t fm_pulse_remaining_samples;
    float pulse;
    float pulse_height;
    float pulse_lp;
    float fm_pulse_lp;
    float retrig_pulse;
    float lp_out;
    float tone_lp;
    stmlib::Svf::History resonator;
  };

  void SaveState(SavedState* dest) const {
    dest->pulse_remaining_samples = pulse_remaining_samples_;
    dest->fm_pulse_remaining_samples = fm_pulse_remaining_samples_;
    dest->pulse = pulse_;
    dest->pulse_height = pulse_height_;
    dest->pulse_lp = pulse_lp_;
    dest->fm_pulse_lp = fm_pulse_lp_;
    dest->retrig_pulse = retrig_pulse_;
    dest->lp_out = lp_out_;
    dest->tone_lp = tone_lp_;
    dest->resonator.s1 = res_state_1_;
    dest->resonator.s2 = res_state_2_;
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    pulse_remaining_samples_ = src.pulse_remaining_samples;
    fm_pulse_remaining_samples_ = src.fm_pulse_remaining_samples;
    pulse_ = src.pulse;
    pulse_height_ = src.pulse_height;
    pulse_lp_ = src.pulse_lp;
    fm_pulse_lp_ = src.fm_pulse_lp;
    retrig_pulse_ = src.retrig_pulse;
    lp_out_ = src.lp_out;
    tone_lp_ = src.tone_lp;
    res_state_1_ = src.resonator.s1;
    res_state_2_ = src.resonator.s2;
  }

 private:
  int pulse_remaining_samples_;
  int fm_pulse_remaining_samples_;
  float pulse_;
  float pulse_height_;
  float pulse_lp_;
  float fm_pulse_lp_;
  float retrig_pulse_;
  float lp_out_;
  float tone_lp_;
  float sustain_gain_;
  float cached_decay_;
  float cached_decay_ratio_;
  float cached_tone_;
  float cached_tone_ratio_;
  bool coefficient_cache_valid_;
  
  // Resonator (Svf) state; its coefficients are recomputed every sample.
  float res_state_1_;
  float res_state_2_;
  
  // Replace the resonator in "free running" (sustain) mode.
  SineOscillator oscillator_;
  
  DISALLOW_COPY_AND_ASSIGN(AnalogBassDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_ANALOG_BASS_DRUM_H_
