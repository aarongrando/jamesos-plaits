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
#ifndef FM1_PLAITS_VSO_HELD_SPLIT
#define FM1_PLAITS_VSO_HELD_SPLIT 1
#endif
#if FM1_PLAITS_VSO_HELD_SPLIT != 0 && FM1_PLAITS_VSO_HELD_SPLIT != 1
#error "FM1_PLAITS_VSO_HELD_SPLIT must be 0 or 1"
#endif

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/oscillator/oscillator.h"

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
#if FM1_PLAITS_VSO_HELD_SPLIT
    if (!enable_sync && !output_phase && !hoist_constant_shape_controls) {
      // Control conditioning of RenderImpl, on copies: the moving path
      // below receives the original arguments and conditions them itself.
      float held_frequency = frequency;
      float held_pw = pw;
      if (held_frequency >= kMaxFrequency) {
        held_frequency = kMaxFrequency;
      }
      if (held_frequency >= 0.25f) {
        held_pw = 0.5f;
      } else {
        CONSTRAIN(held_pw, held_frequency * 2.0f,
                  1.0f - 2.0f * held_frequency);
      }
      if (size && Holds(slave_frequency_, held_frequency, size) &&
          Holds(pw_, held_pw, size) && Holds(waveshape_, waveshape, size)) {
        RenderHeld<false>(out, size);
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
#endif
    RenderImpl<enable_sync, output_phase, hoist_constant_shape_controls, false,
               (!output_phase && !hoist_constant_shape_controls)
                   ? (enable_sync ? kDetectHeld : kQuietRun) : kInterpolated>(
        master_frequency, frequency, pw, waveshape, phase_modulation_amount,
        out, size);
  }

  // Both private PhaseDistortionEngine oscillators start at +0.0f
  // waveshape and render only that shape for their entire lifetime.
  template<bool enable_sync>
  void RenderPhaseDistortion(
      float master_frequency, float frequency, float pw,
      float phase_modulation_amount, float* out, size_t size) {
    // Same control conditioning as RenderImpl.
    if (master_frequency >= kMaxFrequency) {
      master_frequency = kMaxFrequency;
    }
    if (frequency >= kMaxFrequency) {
      frequency = kMaxFrequency;
    }
    if (frequency >= 0.25f) {
      pw = 0.5f;
    } else {
      CONSTRAIN(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    }
    // Precondition: this oscillator has only ever rendered through
    // RenderPhaseDistortion, so waveshape_ is the +0.0f set by Init(). The
    // crossfade weights are then square_amount == 0 and triangle_amount == 1
    // exactly, and the waveshape interpolator is a no-op.

    // A control holds its stored bits for the whole call when the first
    // interpolated step rounds back to the stored value.
    uint32_t previous_pw_bits, pw_bits;
    __builtin_memcpy(&previous_pw_bits, &previous_pw_, sizeof(uint32_t));
    __builtin_memcpy(&pw_bits, &pw_, sizeof(uint32_t));
    if (size && previous_pw_bits == pw_bits &&
        Holds(master_frequency_, master_frequency, size) &&
        Holds(slave_frequency_, frequency, size) && Holds(pw_, pw, size)) {
      // The phase modulation amount may still move: it is interpolated.
      stmlib::ParameterInterpolator phase_modulation(
          &phase_modulation_, phase_modulation_amount, size);
      RenderPhaseDistortionLoop<enable_sync, true>(
          nullptr, nullptr, nullptr, &phase_modulation, 1.0f / pw_,
          1.0f / (1.0f - pw_), true, out, size);
      return;
    }

    stmlib::ParameterInterpolator master_fm(
        &master_frequency_, master_frequency, size);
    stmlib::ParameterInterpolator fm(&slave_frequency_, frequency, size);
    stmlib::ParameterInterpolator pwm(&pw_, pw, size);
    stmlib::ParameterInterpolator phase_modulation(
        &phase_modulation_, phase_modulation_amount, size);

    bool constant_pw = false;
    float constant_slope_up = 0.0f;
    float constant_slope_down = 0.0f;
    if (size != 0u && pw_ >= 0.5f && pw_ < 0.999f &&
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
    RenderPhaseDistortionLoop<enable_sync, false>(
        &master_fm, &fm, &pwm, &phase_modulation, constant_slope_up,
        constant_slope_down, constant_pw, out, size);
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

  enum SyncControlMode { kInterpolated, kDetectHeld, kHeld, kQuietRun };

#if FM1_PLAITS_VSO_HELD_SPLIT
  // Free-running audio with moving controls: the plain interpolated loop.
  // Never inlined, so it keeps its own (XIP) section.
  static __attribute__((noinline)) void RenderMovingXip(
      VariableShapeOscillator* self, float master_frequency, float frequency,
      float pw, float waveshape, float phase_modulation_amount, float* out,
      size_t size) {
    self->RenderImpl<false, false, false, false, kInterpolated>(
        master_frequency, frequency, pw, waveshape, phase_modulation_amount,
        out, size);
  }
#endif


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

  // Free-running or synced audio output with every control holding its
  // stored value for the whole call (see Holds): state in locals, slopes and
  // crossfade weights computed once, and a short path for samples with no
  // phase reset and no edge.
  template<bool enable_sync>
  __attribute__((always_inline)) inline void RenderHeld(
      float* out, size_t size) {
    const float master_frequency = master_frequency_;
    const float slave_frequency = slave_frequency_;
    const float pw = pw_;
    const float square_amount = PLAITS_VSO_MAX(waveshape_ - 0.5f, 0.0f) * 2.0f;
    const float triangle_amount =
        PLAITS_VSO_MAX(1.0f - waveshape_ * 2.0f, 0.0f);
    const float slope_up = 1.0f / pw;
    const float slope_down = 1.0f / (1.0f - pw);
    float master_phase = master_phase_;
    float slave_phase = slave_phase_;
    float next_sample = next_sample_;
    float previous_pw = previous_pw_;
    bool high = high_;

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
        next_sample = 0.0f + ComputeNaiveSample(
            slave_phase, pw, slope_up, slope_down, triangle_amount,
            square_amount);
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
          float value = ComputeNaiveSample(
              slave_phase_at_reset, pw, slope_up, slope_down,
              triangle_amount, square_amount);
          this_sample -= value * ThisBlep(reset_time);
          next_sample -= value * NextBlep(reset_time);
        }
      }

      slave_phase += slave_frequency;
      {
        while (transition_during_reset || !reset) {
          if (!high) {
            if (slave_phase < pw) {
              break;
            }
            float t = (slave_phase - pw) /
                (previous_pw - pw + slave_frequency);
            float triangle_step = (slope_up + slope_down) * slave_frequency;
            triangle_step *= triangle_amount;

            this_sample += square_amount * ThisBlep(t);
            next_sample += square_amount * NextBlep(t);
            this_sample -= triangle_step * ThisIntegratedBlep(t);
            next_sample -= triangle_step * NextIntegratedBlep(t);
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

            this_sample -= (1.0f - triangle_amount) * ThisBlep(t);
            next_sample -= (1.0f - triangle_amount) * NextBlep(t);
            this_sample += triangle_step * ThisIntegratedBlep(t);
            next_sample += triangle_step * NextIntegratedBlep(t);
            high = false;
          }
        }
      }

      if (enable_sync && reset) {
        slave_phase = reset_time * slave_frequency;
        high = false;
      }

      next_sample += ComputeNaiveSample(
          slave_phase, pw, slope_up, slope_down, triangle_amount,
          square_amount);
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
    if (master_frequency >= kMaxFrequency) {
      master_frequency = kMaxFrequency;
    }
    if (frequency >= kMaxFrequency) {
      frequency = kMaxFrequency;
    }
    
    if (frequency >= 0.25f) {
      pw = 0.5f;
    } else {
      CONSTRAIN(pw, frequency * 2.0f, 1.0f - 2.0f * frequency);
    }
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
      bool constant_pw, float* out, size_t size) {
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

      float slope_up;
      float slope_down;
      if (steady || constant_pw) {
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

      float phasor = master_phase;
      if (enable_sync) {
        const float w = 4.0f * (1.0f - master_phase) * master_phase;
        this_sample *= w * (2.0f - w);
        const float p2 = phasor * phasor;
        phasor += (p2 * p2 - phasor) * __builtin_fabsf(pw - 0.5f) * 2.0f;
      }
      const float phase_modulation = phase_modulation_p->Next();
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
