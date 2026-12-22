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
// Continuously variable waveform: triangle > saw > square. Both square and
// triangle have variable slope / pulse-width. Additionally, the phase resets
// can be locked to a master frequency.
//
// A template parameter allows the generation of a master + slave signal,
// which can be used as the phase for phase distortion or modulation synthesis.

#ifndef PLAITS_DSP_OSCILLATOR_VARIABLE_SHAPE_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_VARIABLE_SHAPE_OSCILLATOR_H_

/* Optional code placement for the model-0 VCF render hot path. Keep this
 * independent from the oscillator's exact-control optimization selector. */
#ifndef FM1_PLAITS_VCF_RENDER_RAM
#define FM1_PLAITS_VCF_RENDER_RAM 1
#endif

#if FM1_PLAITS_VCF_RENDER_RAM
#if defined(__APPLE__)
#define FM1_PLAITS_VCF_RAM_CODE \
  __attribute__((section("__TEXT,__ram_audio"), noinline, used))
#else
#define FM1_PLAITS_VCF_RAM_CODE \
  __attribute__((section(".ram_audio.fm1_plaits"), noinline, used))
#endif
#else
#define FM1_PLAITS_VCF_RAM_CODE
#endif

/* Free-running audio render (the Analog VCF's two oscillators): decide once
 * per call whether every control holds its stored value. If so, run the held
 * loop (RenderHeld, placed with the caller); if not, run the plain
 * interpolated loop as its own function in ordinary XIP code, reached through
 * a register-indirect call. 0 restores the single merged loop (kQuietRun).
 * Same float operations either way. */

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#include <algorithm>

#if defined(PLAITS_VARIABLE_SHAPE_OSCILLATOR_TEST_HOOKS)
extern "C" void plaits_variable_shape_oscillator_test_observe(
    uint32_t pw_hoisted, uint32_t waveshape_hoisted);
#endif

namespace plaits {

#if FM1_PLAITS_VCF_RENDER_RAM && defined(FM1_PLAITS_VCF_TU)
/* Match std::min/max's ordered comparisons and reference selection exactly,
 * while keeping these tiny helpers local to the VCF placement translation
 * unit. The out-of-line standard-library template can be beyond PI32's
 * long-jump range from the relocated render path. */
static inline __attribute__((always_inline)) const float&
VcfRamMinLikeStd(const float& a, const float& b) {
  return b < a ? b : a;
}

static inline __attribute__((always_inline)) const float&
VcfRamMaxLikeStd(const float& a, const float& b) {
  return a < b ? b : a;
}

#define PLAITS_VSO_MAX(a, b) VcfRamMaxLikeStd((a), (b))
#else
#define PLAITS_VSO_MAX(a, b) std::max((a), (b))
#endif

#if FM1_PLAITS_VCF_RENDER_RAM && defined(FM1_PLAITS_VCF_TU)
#define PLAITS_VSO_VCF_INLINE __attribute__((always_inline)) inline
#else
#define PLAITS_VSO_VCF_INLINE inline
#endif

class VariableShapeOscillator {
 public:
  VariableShapeOscillator() { }
  ~VariableShapeOscillator() { }

  void Init() {
    master_phase_ = 0.0f;
    slave_phase_ = 0.0f;
    next_sample_ = 0.0f;
    previous_pw_ = 0.5f;
    high_ = false;
  
    master_frequency_ = 0.0f;
    slave_frequency_ = 0.01f;
    pw_ = 0.5f;
    waveshape_ = 0.0f;
    phase_modulation_ = 0.0f;
  }

  void Render(
      float frequency,
      float pw,
      float waveshape,
      float* out,
      size_t size) {
    Render<false, false>(0.0f, frequency, pw, waveshape, 0.0f, out, size);
  }
  
  void Render(
      float master_frequency,
      float frequency,
      float pw,
      float waveshape,
      float* out,
      size_t size) {
    Render<true, false>(
        master_frequency,
        frequency,
        pw,
        waveshape,
        0.0f,
        out, size);
  }
  
  template<bool enable_sync, bool output_phase,
           bool hoist_constant_shape_controls = false>
  void Render(
      float master_frequency,
      float frequency,
      float pw,
      float waveshape,
      float phase_modulation_amount,
      float* out,
      size_t size) {
    static_assert(!hoist_constant_shape_controls ||
                      (!enable_sync && !output_phase),
                  "constant-shape hoist is only valid for free-running audio");
    if (!enable_sync && !output_phase && !hoist_constant_shape_controls) {
      // Control conditioning of RenderImpl, on copies: the moving path
      // below receives the original arguments and conditions them itself.
      const float held_frequency = FiniteMin(frequency, kMaxFrequency);
      const float held_pw = FiniteClamp(pw, held_frequency * 2.0f,
          1.0f - 2.0f * held_frequency);
      if (size && Holds(slave_frequency_, held_frequency, size) &&
          Holds(pw_, held_pw, size) && Holds(waveshape_, waveshape, size)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        auto render = &RenderVcfHeld;
        __asm__ volatile("" : "+r"(render));
        render(this, out, size);
#else
        RenderHeld<false>(out, size);
#endif
        return;
      }
      // The moving loop lives in XIP; this function may be relocated to RAM,
      // out of direct call range, so the address goes through a register.
      void (*moving)(VariableShapeOscillator*, float, float, float, float,
                     float, float*, size_t) = &RenderMovingXip;
      __asm__ volatile("" : "+r"(moving));
      moving(this, master_frequency, frequency, pw, waveshape,
             phase_modulation_amount, out, size);
      return;
    }
    RenderImpl<enable_sync, output_phase, hoist_constant_shape_controls, false,
               (!output_phase && !hoist_constant_shape_controls)
                   ? (enable_sync ? kDetectHeld : kQuietRun) : kInterpolated>(
        master_frequency, frequency, pw, waveshape, phase_modulation_amount,
        out, size);
  }

  // Both private PhaseDistortionEngine oscillators start at +0.0f
  // waveshape and render only that shape for their entire lifetime.
  template<bool enable_sync, bool frequency_capped = false>
  void RenderPhaseDistortion(
      float master_frequency, float frequency, float pw,
      float phase_modulation_amount, float* out, size_t size) {
    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    // PhaseDistortionEngine already limits the shared modulator frequency.
    if (!frequency_capped) frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    // Precondition: this oscillator has only ever rendered through
    // RenderPhaseDistortion, so waveshape_ is the +0.0f set by Init(). The
    // crossfade weights are then square_amount == 0 and triangle_amount == 1
    // exactly, and the waveshape interpolator is a no-op.

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // No reset and no change of slope within this ramp. A 0.0001 margin
    // covers accumulation error over 24 rounded frequency and phase steps.
    if (size == 24 &&
        master_phase_ + FiniteMax(master_frequency_, master_frequency) * 24.0f < 0.9999f &&
        slave_phase_ + FiniteMax(slave_frequency_, frequency) * 24.0f <
            (high_ ? 1.0f : FiniteMin(pw_, pw)) - 0.0001f &&
        (!high_ || slave_phase_ > FiniteMax(pw_, pw) + 0.0001f)) {
      const bool falling = high_;
      float mp = master_phase_, sp = slave_phase_;
      float mf = master_frequency_, sf = slave_frequency_;
      float width = pw_, mod = phase_modulation_;
      float next = next_sample_;
      const float dm = (master_frequency - mf) / 24.0f;
      const float ds = (frequency - sf) / 24.0f;
      const float dw = (pw - width) / 24.0f;
      const float da = (phase_modulation_amount - mod) / 24.0f;
      // The edge check above keeps the slope direction fixed for all
      // 24 samples.
      auto run = [&](bool descending)
          __attribute__((always_inline)) {
#pragma clang loop unroll_count(3)
        for (size_t i = 0; i < 24; ++i) {
          {
#pragma clang fp reassociate(off)
            mf += dm;
            sf += ds;
            mp += mf;
            sp += sf;
            width += dw;
            mod += da;
          }
          if (enable_sync) {
#pragma clang fp reassociate(off) contract(off)
            // Preserve the R3 product order, including the two factors
            // of the modulation envelope before the previous sample.
            const float w = (4.0f - 4.0f * mp) * mp;
            const float p2 = mp * mp;
            const float skew = __builtin_fabsf(width - 0.5f) * 2.0f;
            const float phasor = mp + (p2 * p2 - mp) * skew;
            const float scaled = w * mod;
            out[i] = phasor + (scaled * (2.0f - w)) * next;
          } else {
            out[i] = mp + mod * next;
          }
          next = descending
              ? 1.0f - (sp - width) * PdOpaque(1.0f / (1.0f - width))
              : sp * PdOpaque(1.0f / width);
        }
      };
      if (falling) {
        run(true);
      } else {
        run(false);
      }
      master_phase_ = mp;
      slave_phase_ = sp;
      master_frequency_ = mf;
      slave_frequency_ = sf;
      previous_pw_ = pw_ = width;
      phase_modulation_ = mod;
      next_sample_ = next;
      return;
    }
#endif
    stmlib::ParameterInterpolator master_fm(
        &master_frequency_, master_frequency, size);
    stmlib::ParameterInterpolator fm(&slave_frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
    stmlib::ParameterInterpolator phase_modulation(
        &phase_modulation_, phase_modulation_amount, size);

    // Only the edge path needs both slopes. Let it compute them from
    // the current width instead of testing for a second kind of hold.
    RenderPhaseDistortionLoop<enable_sync, false>(
        &master_fm, &fm, &pwm, &phase_modulation, 0.0f, 0.0f, out, size);
  }

  // Render frames of the modulated sine itself, two phases per frame, while
  // every control holds its stored value. Returns false if one moves.
  // Between edges both phases and the slope are straight lines.
  template<bool enable_sync>
  __attribute__((noinline)) bool TryPhaseDistortionHeld(
      float master_frequency, float frequency, float pw, float amount,
      float* out, size_t frames) {
    const size_t size = 2 * frames;
    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    if (!size || previous_pw_ != pw_ ||
        !Holds(master_frequency_, master_frequency, size) ||
        !Holds(slave_frequency_, frequency, size) || !Holds(pw_, pw, size) ||
        !Holds(phase_modulation_, amount, size)) {
      return false;
    }
    master_frequency = master_frequency_;
    frequency = slave_frequency_;
    pw = pw_;
    amount = phase_modulation_;
    const float slope_up = 1.0f / pw;
    const float slope_down = 1.0f / (1.0f - pw);
    const float per_master = 1.0f / master_frequency;
    const float per_slave = 1.0f / frequency;
    // Phases in units of 2^-27 cycles leave room for 16 cycles.
    const float kUnits = 134217728.0f;
    const auto word = [](float units) __attribute__((always_inline)) {
      return (static_cast<uint32_t>(static_cast<int32_t>(units)) << 5) +
          0x40000000u;
    };
    do {
      const float mp = master_phase_;
      const float sp = slave_phase_;
      float master_limit = 1.0f;
      float slave_limit = high_ ? 1.0f : pw;
      if (!enable_sync) {
        // Inside one binade every rounded phase addition is the same.
        master_limit = BinadeEnd(mp);
        slave_limit = FiniteMin(slave_limit, BinadeEnd(sp));
      }
      // The margin covers the rounding of 96 additions and of this bound.
      const float steps = FiniteMin(
          FiniteMin((master_limit - 0.00001f - mp) * per_master,
                    (slave_limit - 0.00001f - sp) * per_slave),
          static_cast<float>(size));
      size_t n = steps < 4.0f || (high_ && sp < pw)
          ? 0 : static_cast<size_t>(static_cast<int32_t>(steps)) >> 1;
      if (n > frames) n = frames;
      if (!n) {
        float phase[4];
        n = frames < 2 ? frames : 2;
        stmlib::ParameterInterpolator phase_modulation(
            &phase_modulation_, amount, size);
        RenderPhaseDistortionLoop<enable_sync, true>(
            nullptr, nullptr, nullptr, &phase_modulation, slope_up,
            slope_down, phase, 2 * n);
        for (size_t i = 0; i < n; ++i) {
          out[i] = 0.5f * (SinePhaseWord<true>(word(phase[2 * i] * kUnits)) +
              SinePhaseWord<true>(word(phase[2 * i + 1] * kUnits)));
        }
      } else {
        const float gain = high_ ? -slope_down : slope_up;
        const float offset = high_ ? 1.0f + pw * slope_down : 0.0f;
        if (enable_sync) {
          RenderSyncedRun(gain, offset, out, n);
        } else {
          // Step two phase words. Only the first one reads the sample
          // pending from the previous run, which can hold an edge correction.
          const float first_mp = RoundedSum(mp, master_frequency);
          const float first_sp = RoundedSum(sp, frequency);
          const float dm = RoundedSum(first_mp, master_frequency) - first_mp;
          const float ds = RoundedSum(first_sp, frequency) - first_sp;
          const float scale = amount * kUnits;
          uint32_t a = word(first_mp * kUnits + next_sample_ * scale);
          uint32_t b = word((first_mp + dm) * kUnits +
                            (first_sp * gain + offset) * scale);
          const uint32_t step = static_cast<uint32_t>(static_cast<int32_t>(
              dm * kUnits + ds * gain * scale)) << 5;
          const float last = static_cast<float>(static_cast<int32_t>(2 * n - 1));
          master_phase_ = first_mp + dm * last;
          slave_phase_ = first_sp + ds * last;
          next_sample_ = slave_phase_ * gain + offset;
          size_t i = 0;
          do {
            const float x = SinePhaseWord<true>(a);
            const float y = SinePhaseWord<true>(b);
            a = b + step;
            b = a + step;
#if defined(__clang__)
            __asm__("" : "+r"(a), "+r"(b));
#endif
            out[i] = 0.5f * (x + y);
          } while (++i != n);
        }
      }
      out += n;
      frames -= n;
    } while (frames);
    return true;
  }

  // Dual Wave runs three synced oscillators. A ramp whose next rounded
  // addition leaves the same bits will hold those bits for the entire call.
  void RenderDualWave(float master_frequency, float frequency, float pw,
                      float waveshape, float* out, size_t size) {
    RenderImpl<true, false, false, false, kDetectHeld>(
        master_frequency, frequency, pw, waveshape, 0.0f, out, size);
  }

  // HoldPhase / ReleasePhase bracket blocks in which this oscillator is not
  // rendered while another oscillator at the same frequency keeps running.
  // HoldPhase replaces the phase by its offset to the running oscillator;
  // ReleasePhase turns the offset back into a phase, so the two oscillators
  // come back with the phase relation they had.
  // A free-running slave keeps its place relative to the master; a synced
  // slave is corrected by the next master reset anyway.
  float master_phase() const { return master_phase_; }
  void HoldPhase(float running_phase) {
    slave_phase_ = WrapPhase(slave_phase_ - SlaveRatio() * master_phase_);
    master_phase_ = WrapPhase(master_phase_ - running_phase);
  }
  void ReleasePhase(float running_phase) {
    master_phase_ = WrapPhase(master_phase_ + running_phase);
    slave_phase_ = WrapPhase(slave_phase_ + SlaveRatio() * master_phase_);
    high_ = slave_phase_ >= pw_;
  }
  float SlaveRatio() const {
    return master_frequency_ > 0.0f ? slave_frequency_ / master_frequency_
                                    : 0.0f;
  }
  static inline float WrapPhase(float x) {
    x -= static_cast<float>(static_cast<int32_t>(x));
    return x < 0.0f ? x + 1.0f : x;
  }

  inline void set_master_phase(float master_phase) {
    master_phase_ = master_phase;
  }

 private:
  // Always inlined: a caller relocated to RAM cannot reach an XIP copy with
  // a direct call.
  static __attribute__((always_inline)) inline bool Holds(
      float current, float target, size_t size) {
    const float first = current + (target - current) / static_cast<float>(size);
    uint32_t a, b;
    __builtin_memcpy(&a, &current, sizeof(a));
    __builtin_memcpy(&b, &first, sizeof(b));
    return a == b;
  }

  // The end of the power-of-two interval that holds a positive phase.
  static __attribute__((always_inline)) inline float BinadeEnd(float phase) {
    uint32_t bits;
    __builtin_memcpy(&bits, &phase, sizeof(bits));
    bits = (bits & 0x7f800000u) + 0x00800000u;
    __builtin_memcpy(&phase, &bits, sizeof(bits));
    return phase;
  }
  static __attribute__((always_inline)) inline float RoundedSum(
      float a, float b) {
    a += b;
#if defined(__clang__)
    __asm__("" : "+r"(a));
#endif
    return a;
  }

  // Phase distortion between edges: the master phasor bent by the pulse
  // width, plus the slave's slope under a window that closes at each reset.
  __attribute__((always_inline)) inline void RenderSyncedRun(
      float gain, float offset, float* out, size_t frames) {
    const float kUnits = 134217728.0f;
    const float skew = __builtin_fabsf(pw_ - 0.5f) * 2.0f;
    const float straight = (1.0f - skew) * kUnits;
    const float bent = skew * kUnits;
    // The window w * (2 - w) with w = 4 * u is 16 * u * (0.5 - u).
    const float scale = 16.0f * kUnits * phase_modulation_;
    const float modulation_gain = gain * scale;
    const float modulation_offset = offset * scale;
    const float mf = master_frequency_;
    const float sf = slave_frequency_;
    float mp = master_phase_;
    float sp = slave_phase_;
    float modulation = next_sample_ * scale;
    float* const end = out + frames;
    const auto next = [&]() __attribute__((always_inline)) {
      {
#pragma clang fp reassociate(off)
        mp += mf;
        sp += sf;
      }
      const float p2 = mp * mp;
      const float u = mp - p2;
      const float phase = mp * straight + p2 * p2 * bent +
          u * (0.5f - u) * modulation;
      modulation = sp * modulation_gain + modulation_offset;
      return SinePhaseWord<true>(
          (static_cast<uint32_t>(static_cast<int32_t>(phase)) << 5) +
              0x40000000u);
    };
    do {
      const float x = next();
      const float y = next();
      *out++ = 0.5f * (x + y);
    } while (out != end);
    master_phase_ = mp;
    slave_phase_ = sp;
    next_sample_ = sp * gain + offset;
  }

  enum SyncControlMode { kInterpolated, kDetectHeld, kHeld, kQuietRun };

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  friend class VirtualAnalogVCFEngine;

  // Try a fixed-width saw/pulse block before the full edge renderer.
  static __attribute__((noinline)) bool TryVcfHeld(
      VariableShapeOscillator* self, float* out) {
    const float slave_frequency = self->slave_frequency_;
    float slave_phase = self->slave_phase_;
    float next_sample = self->next_sample_;
    const bool high = self->high_;
    const float width = self->pw_;
    if (self->waveshape_ < 0.5f || (high && slave_phase < width) ||
        slave_phase + slave_frequency * 12.0f + 0.0001f >= (high ? 1.0f : width)) {
      return false;
    }
    const float square_amount = (self->waveshape_ - 0.5f) * 2.0f;
    const float pulse = high ? 1.0f : 0.0f;
#pragma clang loop unroll_count(12)
    for (int i = 0; i < 12; ++i) {
#pragma clang fp reassociate(off)
      *out++ = 2.0f * next_sample - 1.0f;
      slave_phase += slave_frequency;
      next_sample = slave_phase + (pulse - slave_phase) * square_amount;
    }
    self->slave_phase_ = slave_phase;
    self->previous_pw_ = self->pw_;
    self->next_sample_ = next_sample;
    return true;
  }

  // Only the VCF sub oscillator starts and stays at half width, free
  // running, with shape target 1. Keep its actual stored shape, including
  // the residual from the first ramp. Leave changing shape to Render().
  static __attribute__((noinline)) bool TryVcfSub(
      VariableShapeOscillator* self, float frequency, float* out) {
#pragma clang fp reassociate(off)
    const float shape = self->waveshape_;
    if (frequency >= kMaxFrequency || shape < 0.5f ||
        shape + (1.0f - shape) / 12.0f != shape) {
      return false;
    }
    float f = self->slave_frequency_;
    float phase = self->slave_phase_;
    float next = self->next_sample_;
    const float amount = (shape - 0.5f) * 2.0f;
    const float df = (frequency - f) / 12.0f;
    // Preserve the rounding of the rising edge denominator on R3.
    // Held uses (f - pw) + previous_pw. Moving uses (f + previous_pw) - pw.
    // Both widths are 0.5 here, but cancelling them changes the BLEP.
    const float bias = f + df == f ? -0.5f : 0.5f;
    bool high = self->high_;
    float limit = high ? 1.0f : 0.5f;
    // Bound the rounded phase ramp as in RenderMovingXip.
    if (phase + FiniteMax(frequency, f) * 12.0f + 0.0001f < limit) {
      const float pulse = high ? 1.0f : 0.0f;
#pragma clang loop unroll_count(12)
      for (int i = 0; i < 12; ++i) {
        *out++ = 2.0f * next - 1.0f;
        f += df;
        phase += f;
        next = phase + (pulse - phase) * amount;
      }
    } else {
      for (int i = 0; i < 12; ++i) {
        float sample = next;
        f += df;
        phase += f;
        next = 0.0f;
        // Fixed half-period edges are farther apart than any phase step.
        if (__builtin_expect(phase >= limit, 0)) {
          const float step = high ? f : (f + bias) - bias;
          const float t = (phase - limit) / step;
          const float u = 1.0f - t;
          const float edge = high ? -1.0f : amount;
          sample += edge * (t * (0.5f * t));
          next = edge * (u * (-0.5f * u));
          if (high) phase -= 1.0f;
          high = !high;
          limit = high ? 1.0f : 0.5f;
        }
        const float pulse = high ? 1.0f : 0.0f;
        next += phase + (pulse - phase) * amount;
        *out++ = 2.0f * sample - 1.0f;
      }
    }
    self->high_ = high;
    self->slave_frequency_ = f;
    self->slave_phase_ = phase;
    self->next_sample_ = next;
    return true;
  }

#endif

  // Free-running audio with moving controls.
  // Never inlined, so it keeps its own (XIP) section.
  static __attribute__((noinline)) void RenderMovingXip(
      VariableShapeOscillator* self, float master_frequency, float frequency,
      float pw, float waveshape, float phase_modulation_amount, float* out,
      size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Use the saw/square mix alone if the entire ramp stays at or above
    // shape 0.5 and no phase edge is possible. Keep the full renderer for
    // any width that needs clamping or any active master ramp.
    if (size == 12 && master_frequency == 0.0f &&
        self->master_frequency_ == 0.0f &&
        frequency < 0.25f && pw >= 2.0f * frequency &&
        pw <= 1.0f - 2.0f * frequency && self->waveshape_ >= 0.5f &&
        (waveshape >= self->waveshape_ || waveshape >= 0.50001f)) {
#pragma clang fp reassociate(off)
      const float max_f = FiniteMax(frequency, self->slave_frequency_);
      const float min_pw = FiniteMin(pw, self->pw_);
      // The largest frequency bounds every phase advance. The low
      // half-cycle must stay below the minimum width. On the high side
      // a wrap triggers a BLEP. Keep the moving width below every
      // phase on that side so the pulse stays constant as well.
      // At most 12 rounded ramp additions below 2 cost less than 1e-5
      // per control, and 1e-4 covers their accumulated phase error.
      const float limit = self->high_ ? 1.0f : min_pw;
      if (self->slave_phase_ + 12.0f * max_f + 0.0001f < limit &&
          (!self->high_ || self->slave_phase_ >
              FiniteMax(self->pw_, pw) + 0.0001f)) {
        const float square = self->high_ ? 1.0f : 0.0f;
        float f = self->slave_frequency_;
        float width = self->pw_;
        float shape = self->waveshape_;
        float phase = self->slave_phase_;
        float next = self->next_sample_;
        const float df = (frequency - f) / 12.0f;
        const float dw = (pw - width) / 12.0f;
        const float ds = (waveshape - shape) / 12.0f;
#pragma clang loop unroll_count(6)
        for (int j = 0; j < 12; ++j) {
          *out++ = 2.0f * next - 1.0f;
          f += df;
          width += dw;
          shape += ds;
          phase += f;
          next = phase + (square - phase) * (2.0f * shape - 1.0f);
        }
        self->slave_phase_ = phase;
        self->slave_frequency_ = f;
        self->pw_ = self->previous_pw_ = width;
        self->waveshape_ = shape;
        self->next_sample_ = next;
        return;
      }
    }
#endif
    self->RenderImpl<false, false, false, false, kInterpolated>(
        master_frequency, frequency, pw, waveshape, phase_modulation_amount,
        out, size);
  }


  // The polyblep expressions of stmlib/dsp/polyblep.h with their constants made
  // opaque. The constants are only used at phase edges; left visible, the
  // compiler hoists them out of the sample loop and pins registers for every
  // sample. Same operations, same results.
  static __attribute__((always_inline)) inline float Opaque(float c) {
    __asm__ volatile("" : "+r"(c));
    return c;
  }
  static __attribute__((always_inline)) inline float ThisBlep(float t) {
    return Opaque(0.5f) * t * t;
  }
  static __attribute__((always_inline)) inline float NextBlep(float t) {
    t = 1.0f - t;
    return Opaque(-0.5f) * t * t;
  }
  static __attribute__((always_inline)) inline float NextIntegratedBlep(
      float t) {
    const float t1 = Opaque(0.5f) * t;
    const float t2 = t1 * t1;
    const float t4 = t2 * t2;
    return Opaque(0.1875f) - t1 + Opaque(1.5f) * t2 - t4;
  }
  static __attribute__((always_inline)) inline float ThisIntegratedBlep(
      float t) {
    return NextIntegratedBlep(1.0f - t);
  }

  // The held oscillator already calls into XIP for quiet runs. Keep its
  // occasional edge path there too, leaving RAM for the two filter loops.
  static __attribute__((noinline)) void RenderVcfHeld(
      VariableShapeOscillator* self, float* out, size_t size) {
    self->RenderHeld<false>(out, size);
  }

  // Free-running or synced audio output with every control holding its
  // stored value for the whole call (see Holds): state in locals, slopes and
  // crossfade weights computed once, and a short path for samples with no
  // phase reset and no edge.
  template<bool enable_sync>
  __attribute__((always_inline)) inline void RenderHeld(
      float* out, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (!enable_sync && size == 12) {
      // Reach the XIP helper from the relocated VCF via a register.
      auto held = &TryVcfHeld;
      __asm__ volatile("" : "+r"(held));
      if (held(this, out)) return;
    }
#endif
    const float master_frequency = master_frequency_;
    const float slave_frequency = slave_frequency_;
    const float pw = pw_;
    const float square_amount = PLAITS_VSO_MAX(waveshape_ - 0.5f, 0.0f) * 2.0f;
    const float triangle_amount =
        PLAITS_VSO_MAX(1.0f - waveshape_ * 2.0f, 0.0f);
    const bool has_triangle = triangle_amount != 0.0f;
    const float slope_up = 1.0f / pw;
    const float slope_down = 1.0f / (1.0f - pw);
    float master_phase = master_phase_;
    float slave_phase = slave_phase_;
    float next_sample = next_sample_;
    float previous_pw = previous_pw_;
    bool high = high_;

    // At most one weight is nonzero. Mix the saw with the pulse above
    // the midpoint or with the triangle below it. Only the triangle
    // needs integrated BLEPs at a width crossing or wrap.
    const auto blend = [=](float phase) __attribute__((always_inline)) {
      if (!has_triangle) {
        const float pulse = phase < pw ? 0.0f : 1.0f;
        return phase + (pulse - phase) * square_amount;
      }
      const float triangle = phase < pw
          ? phase * slope_up
          : 1.0f - (phase - pw) * slope_down;
      return phase + (triangle - phase) * triangle_amount;
    };

    while (size) {
      // Run of quiet samples: no master reset and no slave edge. The phase
      // state never changes class inside the run, so the edge test is one
      // compare against a threshold that is fixed for the whole run.
      const size_t run_start = size;
      const float threshold = high ? 1.0f : pw;
      while (size) {
        float next_master_phase = master_phase;
        if (enable_sync) {
          next_master_phase += master_frequency;
          if (next_master_phase >= 1.0f) {
            break;
          }
        }
        const float next_slave_phase = slave_phase + slave_frequency;
        if (next_slave_phase >= threshold) {
          break;
        }
        master_phase = next_master_phase;
        slave_phase = next_slave_phase;
        const float quiet_this_sample = next_sample;
        next_sample = 0.0f + blend(slave_phase);
        *out++ = (2.0f * quiet_this_sample - 1.0f);
        --size;
      }
      if (size != run_start) {
        previous_pw = pw;
      }
      if (!size) {
        break;
      }
      --size;

      // One full sample: the run ended on a reset or an edge.
      bool reset = false;
      bool transition_during_reset = false;
      float reset_time = 0.0f;

      float this_sample = next_sample;
      next_sample = 0.0f;

      if (enable_sync) {
        master_phase += master_frequency;
        if (master_phase >= 1.0f) {
          master_phase -= 1.0f;
          reset_time = master_phase / master_frequency;

          float slave_phase_at_reset = slave_phase + \
              (1.0f - reset_time) * slave_frequency;
          reset = true;
          if (slave_phase_at_reset >= 1.0f) {
            slave_phase_at_reset -= 1.0f;
            transition_during_reset = true;
          }
          if (!high && slave_phase_at_reset >= pw) {
            transition_during_reset = true;
          }
          const float value = blend(slave_phase_at_reset);
          this_sample -= value * ThisBlep(reset_time);
          next_sample -= value * NextBlep(reset_time);
        }
      }

      slave_phase += slave_frequency;
      {
        // Visit one edge per pass. This still handles a width crossing
        // followed by a wrap, without peeling a second copy of both BLEPs.
        while (transition_during_reset || !reset) {
          if (!high) {
            if (slave_phase < pw) {
              break;
            }
            float t = (slave_phase - pw) /
                (previous_pw - pw + slave_frequency);
            this_sample += square_amount * ThisBlep(t);
            next_sample += square_amount * NextBlep(t);
            if (has_triangle) {
              float triangle_step = (slope_up + slope_down) * slave_frequency;
              triangle_step *= triangle_amount;
              this_sample -= triangle_step * ThisIntegratedBlep(t);
              next_sample -= triangle_step * NextIntegratedBlep(t);
            }
            high = true;
          } else {
            if (slave_phase < 1.0f) {
              break;
            }
            slave_phase -= 1.0f;
            float t = slave_phase / slave_frequency;
            this_sample -= (1.0f - triangle_amount) * ThisBlep(t);
            next_sample -= (1.0f - triangle_amount) * NextBlep(t);
            if (has_triangle) {
              float triangle_step = (slope_up + slope_down) * slave_frequency;
              triangle_step *= triangle_amount;
              this_sample += triangle_step * ThisIntegratedBlep(t);
              next_sample += triangle_step * NextIntegratedBlep(t);
            }
            high = false;
          }
        }
      }

      if (enable_sync && reset) {
        slave_phase = reset_time * slave_frequency;
        high = false;
      }

      // Round the naive crossfade before adding the correction. Keeping
      // the sum separate also prevents reassociation on a sync reset.
      next_sample += Opaque(blend(slave_phase));
      previous_pw = pw;
      *out++ = (2.0f * this_sample - 1.0f);
    }

    master_phase_ = master_phase;
    slave_phase_ = slave_phase;
    next_sample_ = next_sample;
    previous_pw_ = previous_pw;
    high_ = high;
  }

  template<bool enable_sync, bool output_phase,
           bool hoist_constant_shape_controls, bool phase_distortion_triangle,
           SyncControlMode sync_control_mode = kInterpolated>
  __attribute__((always_inline)) inline void RenderImpl(
      float master_frequency, float frequency, float pw, float waveshape,
      float phase_modulation_amount, float* out, size_t size) {
    static_assert(!phase_distortion_triangle || output_phase,
                  "phase distortion requires a phase output");
    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // A Dual Wave block without a master reset or a slave edge needs only
    // the interpolated naive sample. Bound both ramps as in RenderMovingXip,
    // allowing for the rounding of each control and phase addition.
    // The slave bound already excludes advances of a full cycle or more.
    if (enable_sync && !output_phase && sync_control_mode == kDetectHeld &&
        __builtin_expect(size == 12, 1)) {
#pragma clang fp reassociate(off)
      const float max_m = FiniteMax(master_frequency_, master_frequency);
      const float max_s = FiniteMax(slave_frequency_, frequency);
      const float min_pw = FiniteMin(pw_, pw);
      const float limit = high_ ? 1.0f : min_pw;
      // Stay on one side of the shape crossfade, even after rounding.
      const bool square = waveshape_ >= 0.5f &&
          waveshape >= 0.50001f;
      const bool triangle = waveshape_ < 0.5f &&
          waveshape <= 0.49999f;
      // A moving width can pass the phase on the high side without
      // triggering a BLEP. Keep it below the entire phase ramp so
      // the square component stays constant across all twelve samples.
      if (master_phase_ + 12.0f * max_m < 1.0f - 0.0001f &&
          slave_phase_ + 12.0f * max_s + 0.0001f < limit &&
          (square || triangle) &&
          (!high_ || slave_phase_ > FiniteMax(pw_, pw) + 0.0001f)) {
        float m = master_frequency_, f = slave_frequency_;
        float mp = master_phase_, phase = slave_phase_;
        float width = pw_, shape = waveshape_, next = next_sample_;
        const float dm = (master_frequency - m) / 12.0f;
        const float df = (frequency - f) / 12.0f;
        const float dw = (pw - width) / 12.0f;
        const float ds = (waveshape - shape) / 12.0f;
        auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
          *out++ = 2.0f * next - 1.0f;
          f += df;
          phase += f;
          width += dw;
          shape += ds;
        };
        if (__builtin_expect(square, 1)) {
          const float pulse = high_ ? 1.0f : 0.0f;
          // When the first rounded update leaves every control unchanged,
          // only the two phases and the pending sample need to advance.
          if (shape + ds == shape && f + df == f &&
              width + dw == width && m + dm == m) {
            const float amount = 2.0f * shape - 1.0f;
#pragma clang loop unroll_count(12)
            for (int i = 0; i < 12; ++i) {
              *out++ = 2.0f * next - 1.0f;
              mp += m;
              phase += f;
              next = phase + (pulse - phase) * amount;
            }
            master_phase_ = mp;
            slave_phase_ = phase;
            previous_pw_ = width;
            next_sample_ = next;
            return;
          } else if (shape + ds == shape) {
            const float amount = 2.0f * shape - 1.0f;
#pragma clang loop unroll_count(3)
            for (int i = 0; i < 12; ++i) {
              *out++ = 2.0f * next - 1.0f;
              f += df;
              phase += f;
              width += dw;
              next = phase + (pulse - phase) * amount;
            }
          } else {
#pragma clang loop unroll_count(4)
            for (int i = 0; i < 12; ++i) {
              step();
              next = phase + (pulse - phase) * (2.0f * shape - 1.0f);
            }
          }
        } else {
          // The block bounds keep the phase on the same side of the
          // moving width. Choose the triangle slope once for all samples.
          const auto run = [&](bool high) __attribute__((always_inline)) {
#pragma clang loop unroll_count(3)
            for (int i = 0; i < 12; ++i) {
              step();
              const float tri = high
                  ? 1.0f - (phase - width) * PdOpaque(1.0f / (1.0f - width))
                  : phase * PdOpaque(1.0f / width);
              next = phase + (tri - phase) * (1.0f - 2.0f * shape);
            }
          };
          if (high_) {
            run(true);
          } else {
            run(false);
          }
        }
        // Master state is independent on this path. Advance it separately
        // to keep the sample loop's live values in registers.
#pragma clang loop unroll_count(12)
        for (int i = 0; i < 12; ++i) {
          m += dm;
          mp += m;
        }
        master_frequency_ = m;
        slave_frequency_ = f;
        master_phase_ = mp;
        slave_phase_ = phase;
        previous_pw_ = pw_ = width;
        waveshape_ = shape;
        next_sample_ = next;
        return;
      }
    }
#endif
    constexpr bool held_sync_controls = sync_control_mode == kHeld;
    if (sync_control_mode == kDetectHeld && size &&
        (!enable_sync || Holds(master_frequency_, master_frequency, size)) &&
        Holds(slave_frequency_, frequency, size) && Holds(pw_, pw, size) &&
        Holds(waveshape_, waveshape, size)) {
      RenderHeld<enable_sync>(out, size);
      return;
    }

    stmlib::ParameterInterpolator master_fm(
        &master_frequency_, master_frequency, size);
    stmlib::ParameterInterpolator fm(&slave_frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
    stmlib::ParameterInterpolator waveshape_modulation(
        &waveshape_, waveshape, size);
    stmlib::ParameterInterpolator phase_modulation(
        &phase_modulation_, phase_modulation_amount, size);

    /* The VCF can render a full block with unchanged shape controls after
     * their first interpolated step rounds back to the stored value. Check
     * that exact first-step condition without changing either interpolator;
     * every Next() call below still executes in the original order. The
     * fast specialization is restricted to positive finite VCF control ranges
     * with room for interpolation roundoff. */
    bool constant_pw = false;
    bool constant_waveshape = false;
    float constant_slope_up = 0.0f;
    float constant_slope_down = 0.0f;
    float constant_square_amount = 0.0f;
    float constant_triangle_amount = 0.0f;
    if ((hoist_constant_shape_controls || phase_distortion_triangle) &&
        size != 0u && pw_ >= 0.5f && pw_ < 0.999f &&
        pw >= 0.5f && pw < 0.999f) {
      const float first_pw = pwm.subsample(1.0f);
      uint32_t first_pw_bits = 0u;
      uint32_t current_pw_bits = 0u;
      __builtin_memcpy(&first_pw_bits, &first_pw, sizeof(first_pw_bits));
      __builtin_memcpy(&current_pw_bits, &pw_, sizeof(current_pw_bits));
      if (first_pw >= 0.5f && first_pw < 0.999f &&
          first_pw_bits == current_pw_bits) {
        constant_pw = true;
        constant_slope_up = 1.0f / first_pw;
        constant_slope_down = 1.0f / (1.0f - first_pw);
      }
    }
    // The two PhaseDistortionEngine oscillators start at +0.0f and
    // receive +0.0f on every call. Use the stored value for their crossfade
    // weights: folding a literal triangle can change contracted FP results.
    if (phase_distortion_triangle || held_sync_controls) {
      constant_waveshape = true;
      constant_square_amount = PLAITS_VSO_MAX(waveshape_ - 0.5f, 0.0f) * 2.0f;
      constant_triangle_amount = PLAITS_VSO_MAX(1.0f - waveshape_ * 2.0f, 0.0f);
    }
    if (hoist_constant_shape_controls && size != 0u &&
        waveshape_ >= 0.5f && waveshape_ <= 1.001f &&
        waveshape >= 0.5f && waveshape <= 1.001f) {
      const float first_waveshape = waveshape_modulation.subsample(1.0f);
      uint32_t first_waveshape_bits = 0u;
      uint32_t current_waveshape_bits = 0u;
      __builtin_memcpy(&first_waveshape_bits, &first_waveshape,
                       sizeof(first_waveshape_bits));
      __builtin_memcpy(&current_waveshape_bits, &waveshape_,
                       sizeof(current_waveshape_bits));
      if (first_waveshape >= 0.5f && first_waveshape <= 1.001f &&
          first_waveshape_bits == current_waveshape_bits) {
        constant_waveshape = true;
        constant_square_amount =
            PLAITS_VSO_MAX(first_waveshape - 0.5f, 0.0f) * 2.0f;
        constant_triangle_amount =
            PLAITS_VSO_MAX(1.0f - first_waveshape * 2.0f, 0.0f);
      }
    }
#if defined(PLAITS_VARIABLE_SHAPE_OSCILLATOR_TEST_HOOKS)
    if (hoist_constant_shape_controls && size != 0u) {
      plaits_variable_shape_oscillator_test_observe(
          constant_pw ? 1u : 0u, constant_waveshape ? 1u : 0u);
    }
#endif

    if (held_sync_controls) {
      constant_pw = true;
      constant_slope_up = 1.0f / pw_;
      constant_slope_down = 1.0f / (1.0f - pw_);
    }

    float next_sample = next_sample_;
    // Keep the oscillator state in locals: stores through `out` may alias the
    // members as far as the compiler knows, which forced a reload and store of
    // each of them every sample.
    float master_phase = master_phase_;
    float slave_phase = slave_phase_;
    float previous_pw = previous_pw_;
    bool high = high_;
    const float held_master_frequency = master_frequency_;
    const float held_slave_frequency = slave_frequency_;
    const float held_pw = pw_;
    const float held_waveshape = waveshape_;
    
    // kQuietRun (free-running audio only): when the controls hold for the
    // block, runs of samples without a slave edge take a short path ahead of
    // the general loop body, which handles everything else. The general body
    // sees the same held values through its interpolators.
    bool quiet_held = false;
    float quiet_slope_up = 0.0f;
    float quiet_slope_down = 0.0f;
    float quiet_square_amount = 0.0f;
    float quiet_triangle_amount = 0.0f;
    if (sync_control_mode == kQuietRun && size &&
        Holds(slave_frequency_, frequency, size) && Holds(pw_, pw, size) &&
        Holds(waveshape_, waveshape, size)) {
      quiet_held = true;
      quiet_slope_up = 1.0f / held_pw;
      quiet_slope_down = 1.0f / (1.0f - held_pw);
      quiet_square_amount = PLAITS_VSO_MAX(held_waveshape - 0.5f, 0.0f) * 2.0f;
      quiet_triangle_amount =
          PLAITS_VSO_MAX(1.0f - held_waveshape * 2.0f, 0.0f);
    }

    while (size) {
      if (sync_control_mode == kQuietRun && quiet_held) {
        const size_t run_start = size;
        const float threshold = high ? 1.0f : held_pw;
        while (size) {
          const float next_slave_phase = slave_phase + held_slave_frequency;
          if (next_slave_phase >= threshold) {
            break;
          }
          slave_phase = next_slave_phase;
          const float quiet_this_sample = next_sample;
          next_sample = 0.0f + ComputeNaiveSample(
              slave_phase, held_pw, quiet_slope_up, quiet_slope_down,
              quiet_triangle_amount, quiet_square_amount);
          *out++ = (2.0f * quiet_this_sample - 1.0f);
          --size;
        }
        if (size != run_start) {
          previous_pw = held_pw;
        }
        if (!size) {
          break;
        }
      }
      --size;
      bool reset = false;
      bool transition_during_reset = false;
      float reset_time = 0.0f;

      float this_sample = next_sample;
      next_sample = 0.0f;
    
      const float master_frequency = held_sync_controls ? held_master_frequency : master_fm.Next();
      const float slave_frequency = held_sync_controls ? held_slave_frequency : fm.Next();
      const float pw = held_sync_controls ? held_pw : pwm.Next();
      const float waveshape = (phase_distortion_triangle || held_sync_controls) ?
          waveshape_ : waveshape_modulation.Next();
      
      // Between sync resets, pulse-width crossings and wraps there is no
      // BLEP to add. Only one of the two crossfade weights can be nonzero.
      // Test phase against the moving width even on the high half-cycle.
      if (!output_phase && !hoist_constant_shape_controls) {
        const float next_master = master_phase + master_frequency;
        const float next_slave = slave_phase + slave_frequency;
        const bool quiet = (!enable_sync || next_master < 1.0f) &&
            next_slave < (high ? 1.0f : pw);
        if (enable_sync ? __builtin_expect(quiet, 1) : quiet) {
          if (enable_sync) master_phase = next_master;
          slave_phase = next_slave;
          previous_pw = pw;
          const bool pulse = waveshape >= 0.5f;
          if (enable_sync ? __builtin_expect(pulse, 1) : pulse) {
            const float square = next_slave < pw ? 0.0f : 1.0f;
            next_sample = next_slave + (square - next_slave) *
                ((waveshape - 0.5f) * 2.0f);
          } else {
            const float triangle = MovingTriangle(next_slave, pw);
            next_sample = next_slave + (triangle - next_slave) *
                (1.0f - waveshape * 2.0f);
          }
          *out++ = 2.0f * this_sample - 1.0f;
          continue;
        }
      }

      const float square_amount = constant_waveshape ?
          constant_square_amount :
          PLAITS_VSO_MAX(waveshape - 0.5f, 0.0f) * 2.0f;
      const float triangle_amount = constant_waveshape ?
          constant_triangle_amount :
          PLAITS_VSO_MAX(1.0f - waveshape * 2.0f, 0.0f);
      
      const float slope_up = constant_pw ?
          constant_slope_up : 1.0f / (pw);
      const float slope_down = constant_pw ?
          constant_slope_down : 1.0f / (1.0f - pw);

      if (enable_sync) {
        master_phase += master_frequency;
        if (master_phase >= 1.0f) {
          master_phase -= 1.0f;
          reset_time = master_phase / master_frequency;
      
          float slave_phase_at_reset = slave_phase + \
              (1.0f - reset_time) * slave_frequency;
          reset = true;
          if (slave_phase_at_reset >= 1.0f) {
            slave_phase_at_reset -= 1.0f;
            transition_during_reset = true;
          }
          if (!high && slave_phase_at_reset >= pw) {
            transition_during_reset = true;
          }
          float value = ComputeNaiveSample(
              slave_phase_at_reset,
              pw,
              slope_up,
              slope_down,
              triangle_amount,
              square_amount);
          this_sample -= value * stmlib::ThisBlepSample(reset_time);
          next_sample -= value * stmlib::NextBlepSample(reset_time);
        }
      } else if (output_phase) {
        master_phase += master_frequency;
        if (master_phase >= 1.0f) {
          master_phase -= 1.0f;
        }
      }
      
      slave_phase += slave_frequency;
      while (transition_during_reset || !reset) {
        if (!high) {
          if (slave_phase < pw) {
            break;
          }
          float t = (slave_phase - pw) / (previous_pw - pw + slave_frequency);
          float triangle_step = (slope_up + slope_down) * slave_frequency;
          triangle_step *= triangle_amount;
          
          this_sample += square_amount * stmlib::ThisBlepSample(t);
          next_sample += square_amount * stmlib::NextBlepSample(t);
          this_sample -= triangle_step * stmlib::ThisIntegratedBlepSample(t);
          next_sample -= triangle_step * stmlib::NextIntegratedBlepSample(t);
          high = true;
        }
      
        if (high) {
          if (slave_phase < 1.0f) {
            break;
          }
          slave_phase -= 1.0f;
          float t = slave_phase / slave_frequency;
          float triangle_step = (slope_up + slope_down) * slave_frequency;
          triangle_step *= triangle_amount;

          this_sample -= (1.0f - triangle_amount) * stmlib::ThisBlepSample(t);
          next_sample -= (1.0f - triangle_amount) * stmlib::NextBlepSample(t);
          this_sample += triangle_step * stmlib::ThisIntegratedBlepSample(t);
          next_sample += triangle_step * stmlib::NextIntegratedBlepSample(t);
          high = false;
        }
      }
    
      if (enable_sync && reset) {
        slave_phase = reset_time * slave_frequency;
        high = false;
      }
    
      next_sample += ComputeNaiveSample(
          slave_phase,
          pw,
          slope_up,
          slope_down,
          triangle_amount,
          square_amount);
      previous_pw = pw;
      
      if (output_phase) {
        float phasor = master_phase;
        if (enable_sync) {
          // A trick to prevent discontinuities when the phase wraps around.
          const float w = 4.0f * (1.0f - master_phase) * master_phase;
          this_sample *= w * (2.0f - w);
          
          // Apply some asymmetry on the main phasor too.
          const float p2 = phasor * phasor;
          phasor += (p2 * p2 - phasor) * __builtin_fabsf(pw - 0.5f) * 2.0f;
        }
        *out++ = phasor + phase_modulation.Next() * this_sample;
      } else {
        *out++ = (2.0f * this_sample - 1.0f);
      }
    }
    
    master_phase_ = master_phase;
    slave_phase_ = slave_phase;
    previous_pw_ = previous_pw;
    high_ = high;
    next_sample_ = next_sample;
  }
  
  // Phase distortion loop with the oscillator state held in locals. Same
  // float operations, in the same order, as RenderImpl's phase-output path.
  template<bool enable_sync, bool steady>
  __attribute__((always_inline)) inline void RenderPhaseDistortionLoop(
      stmlib::ParameterInterpolator* master_fm_p,
      stmlib::ParameterInterpolator* fm_p,
      stmlib::ParameterInterpolator* pwm_p,
      stmlib::ParameterInterpolator* phase_modulation_p,
      float constant_slope_up, float constant_slope_down,
      float* out, size_t size) {
    float master_phase = master_phase_;
    float slave_phase = slave_phase_;
    float previous_pw = steady ? 0.0f : previous_pw_;
    bool high = high_;
    float next_sample = next_sample_;
    const float held_master_frequency = master_frequency_;
    const float held_slave_frequency = slave_frequency_;
    const float held_pw = pw_;

    float* const end = out + size;
    while (out != end) {
      bool reset = false;
      bool transition_during_reset = false;
      float reset_time = 0.0f;

      float this_sample = next_sample;
      next_sample = 0.0f;

      const float master_frequency =
          steady ? held_master_frequency : master_fm_p->Next();
      const float slave_frequency =
          steady ? held_slave_frequency : fm_p->Next();
      const float pw = steady ? held_pw : pwm_p->Next();

      const float next_master = master_phase + master_frequency;
      const float next_slave = slave_phase + slave_frequency;
      if (next_master < 1.0f && next_slave < (high ? 1.0f : pw)) {
        master_phase = next_master;
        slave_phase = next_slave;
        if (steady) {
          next_sample = ComputeNaiveSamplePd(
              next_slave, pw, constant_slope_up, constant_slope_down);
        } else {
          previous_pw = pw;
          next_sample = MovingTriangle(next_slave, pw);
        }
      } else {
        float slope_up;
        float slope_down;
        if (steady) {
          slope_up = constant_slope_up;
          slope_down = constant_slope_down;
        } else {
          slope_up = 1.0f / (pw);
          slope_down = 1.0f / (1.0f - pw);
        }

        if (enable_sync) {
          master_phase += master_frequency;
          if (master_phase >= 1.0f) {
            master_phase -= 1.0f;
            reset_time = master_phase / master_frequency;

            float slave_phase_at_reset = slave_phase + \
                (1.0f - reset_time) * slave_frequency;
            reset = true;
            if (slave_phase_at_reset >= 1.0f) {
              slave_phase_at_reset -= 1.0f;
              transition_during_reset = true;
            }
            if (!high && slave_phase_at_reset >= pw) {
              transition_during_reset = true;
            }
            float value = ComputeNaiveSamplePd(
                slave_phase_at_reset, pw, slope_up, slope_down);
            this_sample -= value * stmlib::ThisBlepSample(reset_time);
            next_sample -= value * stmlib::NextBlepSample(reset_time);
          }
        } else {
          master_phase += master_frequency;
          if (master_phase >= 1.0f) {
            master_phase -= 1.0f;
          }
        }

        slave_phase += slave_frequency;
        while (transition_during_reset || !reset) {
          if (!high) {
            if (slave_phase < pw) {
              break;
            }
            // When steady, previous_pw == pw, so pw - pw is +0.0f and the
            // denominator is exactly slave_frequency.
            float t = (slave_phase - pw) /
                (steady ? slave_frequency
                        : (previous_pw - pw + slave_frequency));
            // triangle_amount == 1 and square_amount == 0 (the square terms
            // add +0.0f and are dropped).
            float triangle_step = (slope_up + slope_down) * slave_frequency;

            this_sample -= triangle_step * PdThisIntegratedBlep(t);
            next_sample -= triangle_step * PdNextIntegratedBlep(t);
            high = true;
          }

          if (high) {
            if (slave_phase < 1.0f) {
              break;
            }
            slave_phase -= 1.0f;
            float t = slave_phase / slave_frequency;
            float triangle_step = (slope_up + slope_down) * slave_frequency;

            this_sample += triangle_step * PdThisIntegratedBlep(t);
            next_sample += triangle_step * PdNextIntegratedBlep(t);
            high = false;
          }
        }

        if (enable_sync && reset) {
          slave_phase = reset_time * slave_frequency;
          high = false;
        }

        next_sample += ComputeNaiveSamplePd(
            slave_phase, pw, slope_up, slope_down);
        if (!steady) {
          previous_pw = pw;
        }
      }

      float phasor = master_phase;
      const float phase_modulation = phase_modulation_p->Next();
      if (enable_sync) {
        const float w = 4.0f * (1.0f - master_phase) * master_phase;
        const float p2 = phasor * phasor;
        phasor += (p2 * p2 - phasor) * __builtin_fabsf(pw - 0.5f) * 2.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Preserve the R3 product order under relaxed FP on both paths.
        const float scaled = PdOpaque(w * phase_modulation);
        *out++ = PdOpaque(phasor) + PdOpaque(scaled * (2.0f - w)) * this_sample;
        continue;
#else
        // The strict host build rounds the window before modulating.
        this_sample *= w * (2.0f - w);
#endif
      }
      *out++ = phasor + phase_modulation * this_sample;
    }

    master_phase_ = master_phase;
    slave_phase_ = slave_phase;
    if (!steady) {
      previous_pw_ = previous_pw;
    }
    high_ = high;
    next_sample_ = next_sample;
  }

  // Between edges only one slope contributes. Keep the reciprocal rounded
  // before the multiply, as it is when shared with the edge corrections.
  static inline float MovingTriangle(float phase, float pw) {
    return phase < pw
        ? phase * PdOpaque(1.0f / pw)
        : 1.0f - (phase - pw) * PdOpaque(1.0f / (1.0f - pw));
  }

  // Same expressions as stmlib::NextIntegratedBlepSample, with the constants
  // opaque so the compiler materializes them where they are used instead of
  // pinning registers for the whole sample loop.
  static inline float PdOpaque(float c) {
    __asm__ volatile("" : "+r"(c));
    return c;
  }
  static inline float PdNextIntegratedBlep(float t) {
    const float t1 = PdOpaque(0.5f) * t;
    const float t2 = t1 * t1;
    const float t4 = t2 * t2;
    return PdOpaque(0.1875f) - t1 + PdOpaque(1.5f) * t2 - t4;
  }
  static inline float PdThisIntegratedBlep(float t) {
    return PdNextIntegratedBlep(1.0f - t);
  }

  // ComputeNaiveSample with square_amount == 0 and triangle_amount == 1.
  static inline float ComputeNaiveSamplePd(
      float phase, float pw, float slope_up, float slope_down) {
    // Exactly phase + (triangle - phase) up to one rounding of the sum.
    return phase < pw
        ? phase * slope_up
        : 1.0f - (phase - pw) * slope_down;
  }

  PLAITS_VSO_VCF_INLINE float ComputeNaiveSample(
      float phase,
      float pw,
      float slope_up,
      float slope_down,
      float triangle_amount,
      float square_amount) const {
    float saw = phase;
    float square = phase < pw ? 0.0f : 1.0f;
    float triangle = phase < pw
        ? phase * slope_up
        : 1.0f - (phase - pw) * slope_down;
    saw += (square - saw) * square_amount;
    saw += (triangle - saw) * triangle_amount;
    return saw;
  }

  // Oscillator state.
  float master_phase_;
  float slave_phase_;
  float next_sample_;
  float previous_pw_;
  bool high_;

  // For interpolation of parameters.
  float master_frequency_;
  float slave_frequency_;
  float pw_;
  float waveshape_;
  float phase_modulation_;

  DISALLOW_COPY_AND_ASSIGN(VariableShapeOscillator);
};

#undef PLAITS_VSO_MAX
#undef PLAITS_VSO_VCF_INLINE

/* With RAM placement enabled, keep only the free-running, non-phase-output
 * instantiation in the dedicated translation unit below. Other template
 * modes remain ordinary XIP code. */
#if FM1_PLAITS_VCF_RENDER_RAM
extern template void VariableShapeOscillator::Render<false, false, false>(
    float master_frequency,
    float frequency,
    float pw,
    float waveshape,
    float phase_modulation_amount,
    float* out,
    size_t size);
#endif
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_VARIABLE_SHAPE_OSCILLATOR_H_
