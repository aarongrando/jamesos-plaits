// Copyright 2021 Emilie Gillet.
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
// DX7 voice.

#ifndef PLAITS_DSP_FM_VOICE_H_
#define PLAITS_DSP_FM_VOICE_H_

#include "stmlib/stmlib.h"
#include "plaits_config.h"

#include "plaits/dsp/fm/algorithms.h"
#include "plaits/dsp/fm/dx_units.h"
#include "plaits/dsp/fm/envelope.h"
#include "plaits/dsp/fm/patch.h"

// When enabled, the amplitude modulation LFO linearly modulates the amplitude
// of an operator. Otherwise, a more complex formula involving an exponential
// is used, to match Dexed's output.
// #define FAST_OP_LEVEL_MODULATION

namespace plaits {

namespace fm {

#ifndef FM1_SIX_OP_SCALING_REUSE
#define FM1_SIX_OP_SCALING_REUSE 0
#endif
#ifndef FM1_SIX_OP_SCALING_REUSE_TEST
#define FM1_SIX_OP_SCALING_REUSE_TEST 0
#endif
#if FM1_SIX_OP_SCALING_REUSE_TEST && !FM1_SIX_OP_SCALING_REUSE
#error "scaling reuse test instrumentation requires the candidate"
#endif
#if FM1_SIX_OP_SCALING_REUSE_TEST
extern uint32_t fm1_six_op_scaling_reuse_hits;
#endif

template<int num_operators>
class Voice {
 public:
  static constexpr float kLegacySampleRate = 44100.0f;

  Voice() { }
  ~Voice() { }
  
  struct Parameters {
    bool sustain;
    bool gate;
    float note;
    float velocity;
    float brightness;
    float envelope_control;
    float pitch_mod;
    float amp_mod;
  };
  
  inline void Init(
      const Algorithms<num_operators>* algorithms,
      float sample_rate) {
    algorithms_ = algorithms;

    sample_rate_ = sample_rate;
    one_hz_ = 1.0f / sample_rate;
    a0_ = 55.0f / sample_rate;

    const float envelope_scale = kLegacySampleRate * one_hz_;

    for (int i = 0; i < num_operators; ++i) {
      operator_[i].Reset();
      operator_envelope_[i].Init(envelope_scale);
    }
    pitch_envelope_.Init(envelope_scale);
    
    feedback_state_[0] = feedback_state_[1] = 0.0f;
    
    patch_ = NULL;
    gate_ = false;
    note_ = 48.0f;
    normalized_velocity_ = 10.0f;
    scaling_dirty_ = true;
    
    dirty_ = true;
  }
  
  inline void SetPatch(const Patch* patch) {
    patch_ = patch;
    dirty_ = true;
  }
  
  // Pre-compute everything that can be pre-computed once a patch is loaded:
  // - envelope constants
  // - frequency ratios
  inline bool Setup() {
    if (!dirty_) {
      return false;
    }
    
    pitch_envelope_.Set(
        patch_->pitch_envelope.rate,
        patch_->pitch_envelope.level,
        kLegacySampleRate * one_hz_);
    for (int i = 0; i < num_operators; ++i) {
      const Patch::Operator& op = patch_->op[i];

      int level = OperatorLevel(op.level);
      operator_envelope_[i].Set(op.envelope.rate, op.envelope.level, level,
          kLegacySampleRate * one_hz_);
    
      // The level increase caused by keyboard scaling plus velocity
      // scaling should not exceed this number - otherwise it would be
      // equivalent to have an operator with a level above 99.
      level_headroom_[i] = float(127 - level);

      // Pre-compute frequency ratios. Encode the base frequency
      // (1Hz or the root note) as the sign of the ratio.
      float sign = op.mode == 0 ? 1.0f : -1.0f;
      ratios_[i] = sign * FrequencyRatio(op);

      // These are invariant for a loaded patch and can be reused for every
      // render until the next SetPatch/Setup.
      operator_scaling_[i].amp_mod_sensitivity =
          AmpModSensitivity(op.amp_mod_sensitivity);
      operator_scaling_[i].is_modulator =
          algorithms_->is_modulator(patch_->algorithm, i);
    }
    scaling_dirty_ = true;
    dirty_ = false;
    return true;
  }
  
  inline float op_level(int i) const {
    return level_[i];
  }
  
  inline void Render(
      const Parameters& parameters,
      float* temp,
      float* out,
      float* aux,
      size_t size) {
    float* buffers[4] = { out, aux, temp, temp };
    Render(parameters, buffers, size);
  }
  
  inline void Render(
      const Parameters& parameters,
      float* temp,
      size_t size) {
    float* buffers[4] = { temp, temp + size, temp + 2 * size, temp + 2 * size };
    Render(parameters, buffers, size);
  }

#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
  /* Only SixOp's own allocator supplies the disjoint scratch contract. */
  inline void RenderSixOp(const Parameters& parameters, float* temp, size_t size) {
    float* buffers[4] = { temp, temp + size, temp + 2 * size, temp + 2 * size };
    Render(parameters, buffers, size, true);
  }
#endif
  inline void Render(
      const Parameters& parameters,
      float* buffers[4],
      size_t size
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
      , bool internal_disjoint = false
#endif
      ) {
#if FM1_PLAITS_TRIGGER_ALWAYS_PATCHED
    // SixOpEngine (the only user) sets sustain only for an unpatched trigger,
    // which this firmware never produces (plaits_config.h).
    const bool sustain = false;
#else
    const bool sustain = parameters.sustain;
#endif
    if (Setup()) {
      // This prevents a CPU overrun, since there is not enough CPU to perform
      // both a patch setup and a full render in the time alloted for
      // a render. As a drawback, this causes a 0.5ms blank before a new
      // patch starts playing. But this is a clean blank, as opposed to a
      // glitchy overrun.
      return;
    }
    
    const float envelope_rate = float(size);
    const float ad_scale = Pow2Fast<1>(
        (0.5f - parameters.envelope_control) * 8.0f);
    const float r_scale = Pow2Fast<1>(
        -__builtin_fabsf(parameters.envelope_control - 0.3f) * 8.0f);
    const float gate_duration = 1.5f * sample_rate_;
    const float envelope_sample = gate_duration * parameters.envelope_control;
    
    // Apply LFO and pitch envelope modulations.
    const float pitch_envelope = sustain
        ? pitch_envelope_.RenderAtSample(envelope_sample, gate_duration)
        : pitch_envelope_.Render(
              parameters.gate,
              envelope_rate,
              ad_scale,
              r_scale);
    const float pitch_mod = pitch_envelope + parameters.pitch_mod;
    const float f0 = a0_ * 0.25f * stmlib::SemitonesToRatioSafe(
        parameters.note - 9.0f + pitch_mod * 12.0f);
    
    // Sample the note and velocity (used for scaling) only when a trigger
    // is received, or constantly when we are in free-running mode.
    const bool note_on = parameters.gate && !gate_;
    gate_ = parameters.gate;
    if (note_on || sustain) {
#if FM1_SIX_OP_SCALING_REUSE
      const float velocity = NormalizeVelocity(parameters.velocity);
      uint32_t old_velocity_bits, velocity_bits, old_note_bits, note_bits;
      __builtin_memcpy(&old_velocity_bits, &normalized_velocity_, sizeof old_velocity_bits);
      __builtin_memcpy(&velocity_bits, &velocity, sizeof velocity_bits);
      __builtin_memcpy(&old_note_bits, &note_, sizeof old_note_bits);
      __builtin_memcpy(&note_bits, &parameters.note, sizeof note_bits);
      const bool same = old_velocity_bits == velocity_bits && old_note_bits == note_bits &&
          (velocity_bits & 0x7f800000u) != 0x7f800000u &&
          (note_bits & 0x7f800000u) != 0x7f800000u;
      normalized_velocity_ = velocity;
      note_ = parameters.note;
#if FM1_SIX_OP_SCALING_REUSE_TEST
      if (same && !scaling_dirty_) ++fm1_six_op_scaling_reuse_hits;
#endif
      /* Keep pre-existing patch/setup dirtiness even for identical keys. */
      if (!same) scaling_dirty_ = true;
#else
      normalized_velocity_ = NormalizeVelocity(parameters.velocity);
      note_ = parameters.note;
      scaling_dirty_ = true;
#endif
    }
    
    // Reset operator phase if a note on is detected & if the patch requires it.
    if (note_on && patch_->reset_phase) {
      for (int i = 0; i < num_operators; ++i) {
        operator_[i].phase = 0;
      }
    }

    if (scaling_dirty_) {
      for (int i = 0; i < num_operators; ++i) {
        const Patch::Operator& op = patch_->op[i];
        operator_scaling_[i].rate = RateScaling(note_, op.rate_scaling);
        operator_scaling_[i].keyboard =
            KeyboardScaling(note_, op.keyboard_scaling);
        operator_scaling_[i].velocity = normalized_velocity_ *
            float(op.velocity_sensitivity);
      }
      scaling_dirty_ = false;
    }

    // Compute frequencies and amplitudes.
    float f[num_operators];
    float a[num_operators];
    for (int i = 0; i < num_operators; ++i) {
      const Patch::Operator& op = patch_->op[i];
      
      f[i] = ratios_[i] * (ratios_[i] < 0.0f ? -one_hz_ : f0);

      const float rate_scaling = operator_scaling_[i].rate;
      float level = sustain
          ? operator_envelope_[i].RenderAtSample(envelope_sample, gate_duration)
          : operator_envelope_[i].Render(
                parameters.gate,
                envelope_rate * rate_scaling,
                ad_scale,
                r_scale);
      const float kb_scaling = operator_scaling_[i].keyboard;
      const float velocity_scaling = operator_scaling_[i].velocity;
      const float brightness = operator_scaling_[i].is_modulator
          ? (parameters.brightness - 0.5f) * 32.0f
          : 0.0f;
      
      level += 0.125f * std::min(
          kb_scaling + velocity_scaling + brightness,
          level_headroom_[i]);
      
      level_[i] = level;
      
      const float sensitivity = operator_scaling_[i].amp_mod_sensitivity;
#ifdef FAST_OP_LEVEL_MODULATION
      const float level_mod = 1.0f - sensitivity * parameters.amp_mod;
      a[i] = Pow2Fast<2>(-14.0f + level) * level_mod;
#else
      // At zero depth, Pow2Fast<2>(-6.4f) has exponent -7.
      constexpr float fraction = 7.0f - 6.4f;
      constexpr float unmodulated = 1.0f - Pow2Fraction2(fraction) * (1.0f / 128.0f);
      const float level_mod = sensitivity == 0.0f || parameters.amp_mod == 0.0f
          ? unmodulated
          : 1.0f - Pow2Fast<2>(6.4f * (sensitivity * parameters.amp_mod - 1.0f));
      a[i] = Pow2Fast<2>(-14.0f + level * level_mod);
#endif  // FAST_LINEAR_AMPLITUDE_MODULATION
    }
    
    for (int i = 0; i < num_operators; ) {
      const typename Algorithms<num_operators>::RenderCall& call = \
          algorithms_->render_call(patch_->algorithm, i);
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
      if (internal_disjoint && num_operators == 6 && patch_->feedback == 0 &&
          call.n == 1 && call.render_fn == &RenderOperators<1, 0, false> &&
          TryRenderFeedbackZero(&operator_[i], &f[i], &a[i], feedback_state_,
                                buffers[call.output_index], size)) {
        i += call.n;
        continue;
      }
#endif
      (*call.render_fn)(
          &operator_[i],
          &f[i],
          &a[i],
          feedback_state_,
          patch_->feedback,
          buffers[call.input_index],
          buffers[call.output_index],
          size);
      i += call.n;
    }
  }
  
 private:
  const Algorithms<num_operators>* algorithms_;
  float sample_rate_;
  float one_hz_;
  float a0_;
  
  bool gate_;

  Operator operator_[num_operators];
  OperatorEnvelope operator_envelope_[num_operators];
  PitchEnvelope pitch_envelope_;
  
  float normalized_velocity_;
  float note_;

  struct OperatorScaling {
    float rate;
    float keyboard;
    float velocity;
    float amp_mod_sensitivity;
    bool is_modulator;
  };
  OperatorScaling operator_scaling_[num_operators];
  bool scaling_dirty_;
  
  float ratios_[num_operators];
  float level_headroom_[num_operators];
  float level_[num_operators];
  
  float feedback_state_[2];
  
  const Patch* patch_;
  
  bool dirty_;
  
  DISALLOW_COPY_AND_ASSIGN(Voice);
};

}  // namespace fm
  
}  // namespace plaits

#endif  // PLAITS_DSP_FM_VOICE_H_
