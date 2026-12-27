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

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/oscillator/linear_run.h"
#include "plaits/dsp/oscillator/phase_run.h"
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
      if (!TryHeld<false>(this, master_frequency, frequency, pw, waveshape,
                          RUN_WRITE, 1.0f, out, size)) {
        RenderMovingXip(this, master_frequency, frequency, pw, waveshape,
                        phase_modulation_amount, out, size);
      }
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
  PLAITS_COMPACT void RenderPhaseDistortion(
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
#pragma clang loop unroll(disable)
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
            // Round the modulation window before applying it to the sample.
            const float w = (4.0f - 4.0f * mp) * mp;
            const float p2 = mp * mp;
            const float skew = __builtin_fabsf(width - 0.5f) * 2.0f;
            const float phasor = mp + (p2 * p2 - mp) * skew;
            const float window = w * (2.0f - w);
            out[i] = phasor + mod * (next * window);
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

  // Add the original quarter-cycle offset before wrapping the phase.
  static inline float ReadPhase(float phase) {
    const float shifted = (phase + 0.25f) * 134217728.0f;
    return SinePhaseWord<true>(
        static_cast<uint32_t>(static_cast<int32_t>(shifted)) << 5);
  }

  // Render two phases per frame while every control holds its stored value.
  // Between edges both phases and the slope are straight lines.
  template<bool enable_sync>
  PLAITS_COMPACT __attribute__((noinline)) bool TryPhaseDistortionHeld(
      float master_frequency, float frequency, float pw, float amount,
      float* out, size_t frames) {
    const size_t size = 2 * frames;
    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    if (!size || previous_pw_ != pw_ ||
        !RampHolds(master_frequency_, master_frequency, size) ||
        !RampHolds(slave_frequency_, frequency, size) || !RampHolds(pw_, pw, size) ||
        !RampHolds(phase_modulation_, amount, size)) {
      return false;
    }
    master_frequency = master_frequency_;
    frequency = slave_frequency_;
    pw = pw_;
    const float slope_up = 1.0f / pw;
    const float slope_down = 1.0f / (1.0f - pw);
    const float per_master = 1.0f / master_frequency;
    const float per_slave = 1.0f / frequency;
    // Phases in units of 2^-27 cycles leave room for 16 cycles.
    do {
      const float mp = master_phase_;
      const float sp = slave_phase_;
      const float master_limit = 1.0f;
      const float slave_limit = high_ ? 1.0f : pw;
      const float steps = FiniteMin(
          FiniteMin((master_limit - 0.00001f - mp) * per_master,
                    (slave_limit - 0.00001f - sp) * per_slave),
          static_cast<float>(size));
      size_t n = steps < 2.0f || (high_ && sp < pw)
          ? 0 : static_cast<size_t>(static_cast<int32_t>(steps)) >> 1;
      if (n > frames) n = frames;
      if (!n) {
        float phase[2];
        n = 1;
        RenderPhaseDistortionLoop<enable_sync, true>(
            nullptr, nullptr, nullptr, nullptr, slope_up,
            slope_down, phase, 2);
        *out = 0.5f * (ReadPhase(phase[0]) + ReadPhase(phase[1]));
      } else {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        if (pw >= 0.5f && !high_) {
          RenderPhaseSlope<enable_sync, false>(slope_up, out, n);
        } else if (pw >= 0.5f && FallingRunHolds(sp, frequency, n)) {
          RenderPhaseSlope<enable_sync, true>(slope_down, out, n);
        } else
#endif
        RenderPhaseRun<enable_sync>(slope_up, slope_down, out, n);
      }
      out += n;
      frames -= n;
    } while (frames);
    return true;
  }

  // The VCF has already ruled out a held block in TryHeld.
  void RenderMovingVcf(float frequency, float pw, float waveshape,
                       float* out, size_t size) {
    RenderMovingXip(this, 0.0f, frequency, pw, waveshape, 0.0f, out, size);
  }

  // Dual Wave runs three synced oscillators. See TryHeld for held controls.
  PLAITS_COMPACT void RenderDualWave(float master_frequency, float frequency, float pw,
                      float waveshape, float* out, size_t size) {
    RenderImpl<true, false, false, false, kDetectHeld>(
        master_frequency, frequency, pw, waveshape, 0.0f, out, size);
  }

  // Render, add or skip a scaled block whose controls all hold their stored
  // values. Returns false, with nothing rendered, if one of them moves.
  template<bool enable_sync>
  static __attribute__((always_inline)) inline bool TryHeld(
      VariableShapeOscillator* self, float master_frequency, float frequency,
      float pw, float waveshape, RunMode mode, float gain, float* out,
      size_t size) {
    master_frequency = FiniteMin(master_frequency, kMaxFrequency);
    frequency = FiniteMin(frequency, kMaxFrequency);
    pw = FiniteClamp(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    if (!size || (enable_sync &&
                  !RampHolds(self->master_frequency_, master_frequency, size)) ||
        !RampHolds(self->slave_frequency_, frequency, size) ||
        !RampHolds(self->pw_, pw, size) ||
        !RampHolds(self->waveshape_, waveshape, size)) {
      return false;
    }
    RenderHeld<enable_sync>(self, mode, gain, out, size);
    return true;
  }

  inline void set_master_phase(float master_phase) {
    master_phase_ = master_phase;
  }

 private:
  // Between edges the slope is constant. Accumulate the two oscillator
  // phases in floating point before converting to a table position. Stepping
  // the modulated phase word directly loses precision on the falling slope.
  template<bool enable_sync>
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((noinline))
#endif
  PLAITS_COMPACT void RenderPhaseRun(
      float up, float down, float* out, size_t frames) {
    const float width = pw_;
    const float mf = master_frequency_;
    const float sf = slave_frequency_;
    const float amount = phase_modulation_;
    const bool falling = high_;
    float mp = master_phase_, sp = slave_phase_;
    float next_sample = next_sample_;
    const auto next = [&]() __attribute__((always_inline)) {
      mp += mf;
      sp += sf;
      float sample = next_sample;
      const float tri = falling ? 1.0f - (sp - width) * down : sp * up;
      next_sample = sp + (tri - sp);
      float phasor = mp;
      if (enable_sync) {
        const float w = 4.0f * (1.0f - mp) * mp;
        sample *= w * (2.0f - w);
        const float p2 = mp * mp;
        phasor += (p2 * p2 - mp) * __builtin_fabsf(width - 0.5f) * 2.0f;
      }
      return ReadPhase(phasor + amount * sample);
    };
    do {
      const float x = next();
      const float y = next();
      *out++ = 0.5f * (x + y);
    } while (--frames);
    master_phase_ = mp;
    slave_phase_ = sp;
    next_sample_ = next_sample;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Whether a falling run of two phases per frame stays below 1. The edge
  // margin covers 256 rounded additions, but a run can hold 528. The few
  // that do reach 1 go to RenderPhaseRun.
  static __attribute__((always_inline)) inline bool FallingRunHolds(
      float phase, float increment, size_t frames) {
#pragma clang fp reassociate(off)
    if (frames <= 128) return true;
    const float first = RoundedSum(phase, increment);
    const float step = RoundedSum(first, increment) - first;
    return first + step *
        static_cast<float>(static_cast<int32_t>(2 * frames - 1)) < 1.0f;
  }

  // RenderPhaseRun on one slope, bit for bit, for a width of at least 0.5.
  //
  // phase + (triangle - phase) is then the triangle itself. Rising, the
  // triangle lies between the phase and twice the phase, so the difference
  // is exact. Falling, both are multiples of 2^-24 no greater than 1.
  //
  // Falling, while the phase stays in [0.5, 1) every addition after the
  // first adds the same multiple of 2^-24, so the distance from the width
  // can be stepped instead, without rounding. See FallingRunHolds.
  //
  // The remaining savings move powers of two between factors.
  // Defined with its loops in phase_distortion_engine.cc.
  template<bool enable_sync, bool falling>
  __attribute__((noinline)) void RenderPhaseSlope(
      float slope, float* out, size_t frames);
#endif

  enum SyncControlMode { kInterpolated, kDetectHeld, kHeld, kQuietRun };

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  friend class VirtualAnalogVCFEngine;

#endif

  // Free-running audio with moving controls.
  PLAITS_COMPACT static __attribute__((noinline)) void RenderMovingXip(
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

  // The square amount of an oscillator that has only ever been asked for
  // shape 1. The ramp from 0 in 12-frame blocks stalls at 1 - 2^-23.
  static constexpr float kSettledPulse = 1.0f - 1.0f / 4194304.0f;

  // A straight run of n > 0 frames of the settled pulse, at any phase below
  // its edge or from 0.5 above it, or of an exact pulse at any phase. Returns
  // the phase after the run.
  //
  // x + (level - x) * kSettledPulse - 0.5 takes a few constant values
  // in turn. The limits below are where it changes, checked for every phase,
  // together with 0.125, 0.25 and 0.5 so that a stretch never leaves
  // its binade. Fill each stretch at once.
  static __attribute__((noinline)) float SettledPulseRun(
      float x, float f, float per_f, float amount, bool high, float scale,
      bool add,
      float* out, size_t n) {
#pragma clang fp reassociate(off)
    static const float limits[] = {
      0.015625f, 0.03125f, 0.0625f, 0x1.400002p-4f, 0.125f, 0x1.400002p-3f,
      0.25f, 0x1.400002p-2f, 0.4375f, 0.5f, 0x1.400002p-1f, 0.875f, 1.0f,
      0.6875f, 0.84375f, 1.0f };
    const float* limit = high ? &limits[13] : &limits[0];
    const float level = high ? 1.0f : 0.0f;
    do {
      while (*limit <= x) ++limit;
      const float y = ((x + (level - x) * amount) - 0.5f) * scale;
      // Whole steps to the last frame of the stretch. From the second one
      // on, all additions within a binade add the same amount: see
      // AdvancePhase.
      const float span = (*limit - x) * per_f;
      const int32_t left = static_cast<int32_t>(n) - 1;
      int32_t steps = span < left ? static_cast<int32_t>(span) : left;
      if (steps >= 2) {
        const float first = RoundedSum(x, f);
        const float step = RoundedSum(first, f) - first;
        float end = first + step * static_cast<float>(steps - 1);
        // The rounded step can exceed the increment, by a lot when it is tiny.
        while (end >= *limit && steps > 1) {
          --steps;
          end = first + step * static_cast<float>(steps - 1);
        }
        if (end >= *limit) {
          // A half-ulp increment can round up at the very first step.
          steps = 0;
          end = x;
        } else if ((FloatBits(x) ^ FloatBits(end)) >> 23) {
          // Only below the first limit.
          --steps;
          end = AdvanceRun(x, f, per_f, steps);
        }
        x = end;
      } else {
        steps = 0;
      }
      x = RoundedSum(x, f);
      size_t m = steps + 1;
      n -= m;
      const auto put = [&](size_t i) __attribute__((always_inline)) {
        out[i] = add ? out[i] + y : y;
      };
      const auto fill = [&]() __attribute__((always_inline)) {
        for (; m >= 8; m -= 8, out += 8) {
          put(0); put(1); put(2); put(3); put(4); put(5); put(6); put(7);
        }
        if (m & 4) {
          put(0); put(1); put(2); put(3);
          out += 4;
        }
        if (m & 2) {
          put(0); put(1);
          out += 2;
        }
        if (m & 1) {
          put(0);
          ++out;
        }
      };
      fill();
    } while (n);
    return x;
  }

  // Free-running or synced audio with every control holding its stored value
  // (see Holds). Straight runs up to the next reset or edge, then single
  // frames across it. Scaled by gain and written, added or left out.
  template<bool enable_sync>
  static __attribute__((noinline)) void RenderHeld(
      VariableShapeOscillator* self, RunMode mode, float gain, float* out,
      size_t size) {
    const float master_frequency = self->master_frequency_;
    const float slave_frequency = self->slave_frequency_;
    const float pw = self->pw_;
    const float waveshape = self->waveshape_;
    const float square_amount = FiniteMax(waveshape - 0.5f, 0.0f) * 2.0f;
    const float triangle_amount = FiniteMax(1.0f - waveshape * 2.0f, 0.0f);
    const bool has_triangle = triangle_amount != 0.0f;
    const float slope_up = 1.0f / pw;
    const float slope_down = 1.0f / (1.0f - pw);
    const float per_master = enable_sync ? 1.0f / master_frequency : 0.0f;
    const float per_slave = 1.0f / slave_frequency;
    float master_phase = self->master_phase_;
    float slave_phase = self->slave_phase_;
    float next_sample = self->next_sample_;
    float previous_pw = self->previous_pw_;
    bool high = self->high_;

    // Keep the reference crossfade in the phase domain. Stepping the
    // output itself rounds each addition before the next one.
    const auto blend = [&](float phase) __attribute__((always_inline)) {
      if (enable_sync) {
        return self->ComputeNaiveSample(
            phase, pw, slope_up, slope_down, triangle_amount, square_amount);
      }
      // The same without the half of the crossfade that is zero.
      float shape = 1.0f;
      if (has_triangle) {
        shape -= (phase - pw) * slope_down;
        if (phase < pw) shape = phase * slope_up;
      } else if (phase < pw) {
        shape = 0.0f;
      }
      return phase + (shape - phase) *
          (has_triangle ? triangle_amount : square_amount);
    };

    do {
      // Frames that stay clear of the next reset and of the next edge, with
      // a margin for rounding up to kMaxRunSize additions and this bound.
      float steps = ((high ? 1.0f : pw) - 0.00001f - slave_phase) * per_slave;
      if (enable_sync) {
        steps = FiniteMin(steps,
                          (1.0f - 0.00001f - master_phase) * per_master);
      }
      steps = FiniteMin(steps, static_cast<float>(static_cast<int32_t>(size)));
      if (steps >= 2.0f && !(high && slave_phase < pw)) {
        const size_t n = static_cast<size_t>(static_cast<int32_t>(steps));
        if (!enable_sync && mode == RUN_SKIP) {
          slave_phase = AdvanceRun(slave_phase, slave_frequency, per_slave, n);
        } else {
          const float level = high ? 1.0f : 0.0f;
          const float first = (next_sample - 0.5f) * (2.0f * gain);
          *out = mode == RUN_ADD ? *out + first : first;
          ++out;
          slave_phase += slave_frequency;
          // An exact 1 gives a constant. The settled pulse has few levels, but
          // high notes would spend more on finding them than on the pulse.
          if (square_amount >= kSettledPulse && n > 16 &&
              (square_amount == 1.0f ||
               (square_amount == kSettledPulse && per_slave > 48.0f &&
                (!high || slave_phase >= 0.5f)))) {
            slave_phase = SettledPulseRun(
                slave_phase, slave_frequency, per_slave, square_amount, high,
                2.0f * gain,
                mode == RUN_ADD, out, n - 1);
            out += n - 1;
          } else {
            const float base = high ? pw : 0.0f;
            const float slope = high ? -slope_down : slope_up;
            const float amount = has_triangle ? triangle_amount : square_amount;
            // Dual Wave: the pulse is zero or one, and the added oscillator
            // always has gain 0.5. Dropping the terms with 0 or 1 keeps
            // every rounding of the general expression below.
            const auto pulse = [&](bool one, bool add, bool minus) __attribute__((always_inline)) {
#pragma clang loop unroll_count(4)
              for (size_t i = 1; i < n; ++i) {
#pragma clang fp reassociate(off)
                const float x = slave_phase;
                slave_phase += slave_frequency;
                const float value =
                    one ? x + (1.0f - x) * amount : x - x * amount;
                *out = add ? *out + (value - 0.5f)
                    : minus ? 0.5f - value : (value - 0.5f) * (2.0f * gain);
                ++out;
              }
            };
            const auto run = [&](bool triangle, bool add) __attribute__((always_inline)) {
#pragma clang loop unroll_count(enable_sync ? 2 : 4)
              for (size_t i = 1; i < n; ++i) {
#pragma clang fp reassociate(off)
                const float x = slave_phase;
                slave_phase += slave_frequency;
                const float shape = triangle ? level + (x - base) * slope : level;
                const float value = x + (shape - x) * amount;
                const float sample = (value - 0.5f) * (2.0f * gain);
                *out = add ? *out + sample : sample;
                ++out;
              }
            };
            if (enable_sync && !has_triangle) {
              if (mode == RUN_ADD) {
                if (high) pulse(true, true, false); else pulse(false, true, false);
              } else if (gain == -0.5f) {
                if (high) pulse(true, false, true); else pulse(false, false, true);
              } else {
                if (high) pulse(true, false, false); else pulse(false, false, false);
              }
            } else if (mode == RUN_ADD) {
              if (has_triangle) run(true, true); else run(false, true);
            } else {
              if (has_triangle) {
                run(true, false);
              } else if (high) {
                pulse(true, false, false);
              } else {
                pulse(false, false, false);
              }
            }
          }
        }
        if (enable_sync) {
          master_phase = n < 24
              ? AdvancePhase(master_phase, master_frequency, n)
              : AdvanceRun(master_phase, master_frequency, per_master, n);
        }
        if (enable_sync) {
          // The run stayed on one side of the edge.
          float shape = high ? 1.0f : 0.0f;
          float amount = square_amount;
          if (has_triangle) {
            shape = high ? 1.0f - (slave_phase - pw) * slope_down
                         : slave_phase * slope_up;
            amount = triangle_amount;
          }
          next_sample = slave_phase + (shape - slave_phase) * amount;
        } else {
          next_sample = blend(slave_phase);
        }
        previous_pw = pw;
        size -= n;
        // Two frames no longer fit before the next edge or reset, so the
        // next one goes straight to the single step.
        if (!size) break;
      }
      --size;

      bool reset = false;
      bool transition_during_reset = false;
      float reset_time = 0.0f;

      float this_sample = next_sample;
      next_sample = 0.0f;

      if (enable_sync) {
        master_phase += master_frequency;
        if (master_phase >= 1.0f) {
          master_phase -= 1.0f;
          // The reset becomes the slave's next phase. Rounding a reciprocal
          // first can put a later edge on the other side of the pulse width.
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
      // Visit one edge per pass. This still handles a width crossing
      // followed by a wrap, without peeling a second copy of both BLEPs.
      while (transition_during_reset || !reset) {
        float t;
        float step;
        if (!high) {
          if (slave_phase < pw) {
            break;
          }
          t = (slave_phase - pw) / (previous_pw - pw + slave_frequency);
          step = square_amount;
        } else {
          if (slave_phase < 1.0f) {
            break;
          }
          slave_phase -= 1.0f;
          t = slave_phase / slave_frequency;
          step = triangle_amount - 1.0f;
        }
        this_sample += step * ThisBlep(t);
        next_sample += step * NextBlep(t);
        if (has_triangle) {
          float triangle_step = (slope_up + slope_down) * slave_frequency;
          triangle_step *= high ? triangle_amount : -triangle_amount;
          this_sample += triangle_step * ThisIntegratedBlep(t);
          next_sample += triangle_step * NextIntegratedBlep(t);
        }
        high = !high;
      }

      if (enable_sync && reset) {
        slave_phase = reset_time * slave_frequency;
        high = false;
      }

      next_sample += Opaque(blend(slave_phase));
      previous_pw = pw;
      if (enable_sync || mode != RUN_SKIP) {
        const float sample = (this_sample - 0.5f) * (2.0f * gain);
        *out = mode == RUN_ADD ? *out + sample : sample;
        ++out;
      }
    } while (size);

    self->master_phase_ = master_phase;
    self->slave_phase_ = slave_phase;
    self->next_sample_ = next_sample;
    self->previous_pw_ = previous_pw;
    self->high_ = high;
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
          if (shape + ds == shape) {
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
        RampHolds(slave_frequency_, frequency, size) && RampHolds(pw_, pw, size) &&
        RampHolds(waveshape_, waveshape, size)) {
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
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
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
      const float phase_modulation =
          steady ? phase_modulation_ : phase_modulation_p->Next();
      if (enable_sync) {
        const float w = 4.0f * (1.0f - master_phase) * master_phase;
        const float p2 = phasor * phasor;
        phasor += (p2 * p2 - phasor) * __builtin_fabsf(pw - 0.5f) * 2.0f;
        this_sample *= w * (2.0f - w);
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

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_VARIABLE_SHAPE_OSCILLATOR_H_
