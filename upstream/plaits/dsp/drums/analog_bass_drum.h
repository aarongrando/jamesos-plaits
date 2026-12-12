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
#include "stmlib/dsp/positive_reciprocal.h"
#include "stmlib/dsp/units.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

/* Device-only placement of the call-free kick render loop in RAM code. Its
 * callers stay in XIP flash, beyond direct-call range of RAM, so Render()
 * reaches the RAM copy through a volatile member-function pointer (as
 * ResonatorSvf reaches its paired kernel). */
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
  
  // Same seed and two refinements as PositiveReciprocalTwoStep. The
  // device always takes that branch. At decay <= 1 and f <= 0.4 the
  // resonance is between 1 and 62000. The dirty tangent g is below
  // 2.1, so 1 + r*g + g*g is between 1 and 8 as well.
  static inline float KickReciprocal(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t bits;
    __builtin_memcpy(&bits, &x, sizeof(bits));
    bits = 0x7ef311c3u - bits;
    float y;
    __builtin_memcpy(&y, &bits, sizeof(y));
    y *= 2.0f - x * y;
    y *= 2.0f - x * y;
    return y;
#else
    return stmlib::PositiveReciprocalTwoStep(x);
#endif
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
    float g, rg, h;
    const auto tune = [&](float frequency) {
      const float f = FiniteMin(frequency, 0.4f);
      g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(f);
      rg = KickReciprocal(1.0f + q * f) + g;
      h = KickReciprocal(1.0f + rg * g);
    };
    if (!feedback) tune(f0);
    const float tone_f = FiniteMin(4.0f * f0 * cached_tone_ratio_, 1.0f);
    // Preserve the R3 grouping of the original filter, exciter and leak.
    const float leak = tone * 0.08f + 0.02f;
    const float decay = 1.0f - 1.0f / (0.2e-3f * kSampleRate);
    const float k = 1.0f / (0.1e-3f * kSampleRate);
    float p = pulse_, pl = pulse_lp_, fm = fm_pulse_lp_;
    float retrig = retrig_pulse_;
    float lp = lp_out_;
    float low = tone_lp_;
    float s1 = res_state_1_, s2 = res_state_2_;
    while (size--) {
#pragma clang fp reassociate(off)
      float pulse = fixed_pulse;
      if (feedback) {
        const float x = 10.0f * lp - 1.0f;
        const float punch = x < 0.0f ? (1.4f * x) / (1.0f - (x + x)) : x;
        const float fm = (punch * 0.08f + (0.08f * 0.7f)) * self_fm_amount;
        tune(f0 * (1.0f + fm));
      } else if (!settled) {
        p *= decay;
        pl += k * (p - pl);
        fm += k * (0.0f - fm);
        const float x = p * 1.044f - pl;
        pulse = x < 0.0f ? x * 1.4f / (1.0f + __builtin_fabsf(x + x)) : x;
      }
      retrig *= 1.0f - 1.0f / (0.05f * kSampleRate);
      const float in = ((pulse - retrig * 0.2f) * 0.001f) / f0;
      const float d = ((in - (s2 + rg * s1)) * g) * h;
      const float bp = d + s1;
      s1 = d + bp;
      lp = g * bp + s2;
      s2 = g * bp + lp;
      low += ((pulse * leak - low) + bp) * tone_f;
      *out++ = low;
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
    if (!fm_pulse_remaining_samples_ && self_fm_amount == 0.0f &&
        fm_pulse_lp_ < 1.0e-8f) {
      RenderTail<false>(settled, fixed_pulse, f0, tone, q, 0.0f, out, size);
      return;
    }
    // At its decay fixed point the FM pulse is zero or subnormal.
    // Adding its contribution to 1 rounds to exactly 1.
    if (settled) {
      RenderTail<true>(true, fixed_pulse, f0, tone, q, self_fm_amount, out, size);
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
    // sample with the two-step reciprocal and whose state
    // lives in res_state_1_/res_state_2_. The two trigger pulse counters stay
    // in the object: they are only touched during the first samples after a
    // trigger, which take a rarely used branch.
    const float pulse_height = pulse_height_;
    float pulse_state = pulse_;
    float pulse_lp = pulse_lp_;
    float fm_pulse_lp = fm_pulse_lp_;
    float retrig_pulse = retrig_pulse_;
    float lp_out = lp_out_;
    float tone_lp = tone_lp_;
    float s1 = res_state_1_;
    float s2 = res_state_2_;
    
    while (size--) {
      // Q39 / Q40, Q41 / Q42
      float pulse;
      if (settled) {
        pulse = fixed_pulse;
        retrig_pulse *= 1.0f - 1.0f / kRetrigPulseDuration;
      } else {
        float fm_pulse = 0.0f;
        if (__builtin_expect(
                (pulse_remaining_samples_ | fm_pulse_remaining_samples_) != 0, 0)) {
          if (pulse_remaining_samples_) {
            --pulse_remaining_samples_;
            pulse = pulse_remaining_samples_ ? pulse_height : pulse_height - 1.0f;
            pulse_state = pulse;
          } else {
            pulse_state *= 1.0f - 1.0f / kPulseDecayTime;
            pulse = pulse_state;
          }
          if (fm_pulse_remaining_samples_) {
            --fm_pulse_remaining_samples_;
            fm_pulse = 1.0f;
            // C39 / C52
            retrig_pulse = fm_pulse_remaining_samples_ ? 0.0f : -0.8f;
          } else {
            retrig_pulse *= 1.0f - 1.0f / kRetrigPulseDuration;
          }
        } else {
          pulse_state *= 1.0f - 1.0f / kPulseDecayTime;
          pulse = pulse_state;
          // C39 / R161
          retrig_pulse *= 1.0f - 1.0f / kRetrigPulseDuration;
        }
        // C40 / R163 / R162 / D83
        ONE_POLE(pulse_lp, pulse, 1.0f / kPulseFilterTime);
        pulse = Diode((pulse - pulse_lp) + pulse * 0.044f);
        ONE_POLE(fm_pulse_lp, fm_pulse, 1.0f / kPulseFilterTime);
      }
      // Q43 and R170 leakage
      const float punch = self_fm_amount == 0.0f
          ? 0.0f : 0.7f + Diode(10.0f * lp_out - 1.0f);

      // Q43 / R165
      float attack_fm = fm_pulse_lp * 1.7f * attack_fm_amount;
      float self_fm = punch * 0.08f * self_fm_amount;
      float f = f0 * (1.0f + attack_fm + self_fm);
      // Both FM contributions are nonnegative for the engine controls.
      f = FiniteMin(f, 0.4f);

      float resonator_out;
      {
        // Svf::set_f_q_uncached[_two_step]<FREQUENCY_DIRTY>(f, 1.0f + q * f)
        const float resonance = 1.0f + q * f;
        const float g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(f);
        const float r = KickReciprocal(resonance);
        const float h =
            KickReciprocal(1.0f + r * g + g * g);
        // Svf::Process<FILTER_MODE_BAND_PASS, FILTER_MODE_LOW_PASS>
        const float in = (pulse - retrig_pulse * 0.2f) * scale;
        float bp, lp;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        {
#pragma clang fp reassociate(off)
          // Preserve the device filter's original rounding order when
          // both Newton steps are visible to the optimizer.
          const float d = ((in - (s2 + (r + g) * s1)) * g) * h;
          bp = d + s1;
          s1 = d + bp;
        }
#else
        float hp;
        hp = (in - r * s1 - g * s1 - s2) * h;
        bp = g * hp + s1;
        s1 = g * hp + bp;
#endif
        lp = g * bp + s2;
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
