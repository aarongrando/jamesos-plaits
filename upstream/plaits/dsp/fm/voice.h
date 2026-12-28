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

#if FM1_FM_R3_KERNELS
 private:
  // What consecutive blocks share while the note, the gate, the macro
  // controls and the size hold. Only the envelopes and a moving pitch need
  // new work. Call Invalidate() when anything else changes.
  struct OperatorControl;
  struct BlockCache {
    RenderContext context;
    const RenderCall* calls;
    const RenderCall* last_calls;  // For the last block before other work.
    RenderCall direct[num_operators];
    float envelope_scale;
    float pitch_mod;
    float pitch_step;
    OperatorControl* moving;
    bool ready;
    bool relink;  // Another set of envelopes moves from the next block on.
  };

 public:
  inline void Invalidate() { cache_.ready = false; }
  // The number of samples of the blocks prepared for.
  inline size_t block_size() const { return cache_.context.size; }
#endif
  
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
  
  PLAITS_COLD_INIT_ATTR inline void Init(
      const Algorithms<num_operators>* algorithms,
      float sample_rate) {
    algorithms_ = algorithms;

    sample_rate_ = sample_rate;
    one_hz_ = 1.0f / sample_rate;
    a0_ = 0.25f * (55.0f / sample_rate);

    const float envelope_scale = kLegacySampleRate * one_hz_;

    for (int i = 0; i < num_operators; ++i) {
      operator_[i].Reset();
      control_[i].envelope.Init(envelope_scale);
    }
    pitch_envelope_.Init(envelope_scale);
    
    feedback_state_[0] = feedback_state_[1] = 0.0f;
    
    patch_ = NULL;
    gate_ = false;
    note_ = 48.0f;
    normalized_velocity_ = 10.0f;
    scaling_dirty_ = true;
    
    dirty_ = true;
#if FM1_FM_R3_KERNELS
    cache_.ready = false;
    cache_.context.size = 0;
#endif
  }
  
  // What outlives a patch change. Setup() derives everything else.
  struct State {
    Operator operators[num_operators];
    OperatorEnvelope::State envelopes[num_operators];
    PitchEnvelope::State pitch_envelope;
    float feedback[2];
    float normalized_velocity;
    float note;
    bool gate;
  };

  PLAITS_COLD_INIT_ATTR inline void SaveState(State* dest) const {
    for (int i = 0; i < num_operators; ++i) {
      dest->operators[i] = operator_[i];
      control_[i].envelope.SaveState(&dest->envelopes[i]);
    }
    pitch_envelope_.SaveState(&dest->pitch_envelope);
    dest->feedback[0] = feedback_state_[0];
    dest->feedback[1] = feedback_state_[1];
    dest->normalized_velocity = normalized_velocity_;
    dest->note = note_;
    dest->gate = gate_;
  }

  // Call SetPatch() before the next Render().
  PLAITS_COLD_INIT_ATTR inline void RestoreState(const State& src) {
    for (int i = 0; i < num_operators; ++i) {
      operator_[i] = src.operators[i];
      control_[i].envelope.RestoreState(src.envelopes[i]);
    }
    pitch_envelope_.RestoreState(src.pitch_envelope);
    feedback_state_[0] = src.feedback[0];
    feedback_state_[1] = src.feedback[1];
    normalized_velocity_ = src.normalized_velocity;
    note_ = src.note;
    gate_ = src.gate;
    patch_ = NULL;
    scaling_dirty_ = true;
    dirty_ = true;
#if FM1_FM_R3_KERNELS
    cache_.ready = false;
#endif
  }

  inline void SetPatch(const Patch* patch) {
    patch_ = patch;
    dirty_ = true;
#if FM1_FM_R3_KERNELS
    cache_.ready = false;
#endif
  }
  
  // Pre-compute everything that can be pre-computed once a patch is loaded:
  // - envelope constants
  // - frequency ratios
  PLAITS_COLD_INIT_ATTR inline bool Setup() {
    if (!dirty_) {
      return false;
    }
    
    pitch_envelope_.Set(
        patch_->pitch_envelope.rate,
        patch_->pitch_envelope.level,
        kLegacySampleRate * one_hz_);
#if FM1_FM_R3_KERNELS
    bool modulated = false;
#endif
    for (int i = 0; i < num_operators; ++i) {
      const Patch::Operator& op = patch_->op[i];

      int level = OperatorLevel(op.level);
      control_[i].envelope.Set(op.envelope.rate, op.envelope.level, level,
          kLegacySampleRate * one_hz_);
    
      // The level increase caused by keyboard scaling plus velocity
      // scaling should not exceed this number - otherwise it would be
      // equivalent to have an operator with a level above 99.
      // Store headroom, key offset and brightness in envelope units.
      // The factor of 1/8 is exact for the DX level and key ranges.
      control_[i].headroom = float(127 - level) * 0.125f;

      // A positive ratio follows pitch. On R3 a negative entry stores
      // the fixed frequency, already normalized to the sample rate.
      const float ratio = FrequencyRatio(op);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Scale once per patch. The binary exponent shift commutes with
      // multiplication by f0, including at the Nyquist clamp.
      control_[i].ratio = kFrequencyScale *
          (op.mode == 0 ? ratio : -one_hz_ * ratio);
#else
      control_[i].ratio = op.mode == 0 ? ratio : -ratio;
#endif

      // These are invariant for a loaded patch and can be reused for every
      // render until the next SetPatch/Setup.
      control_[i].amp_mod_sensitivity =
          AmpModSensitivity(op.amp_mod_sensitivity);
#if FM1_FM_R3_KERNELS
      control_[i].level_mod = Unmodulated();
      control_[i].target = &targets_[2 * i + 1];
      modulated |= control_[i].amp_mod_sensitivity != 0.0f;
#endif
      control_[i].brightness_mask =
          algorithms_->is_modulator(patch_->algorithm, i) ? ~0u : 0u;
    }
    scaling_dirty_ = true;
#if FM1_FM_R3_KERNELS
    level_modulated_ = modulated;
    cache_.relink = true;
#endif
    dirty_ = false;
    return true;
  }
  
#if !FM1_FM_R3_KERNELS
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
#endif

#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH || FM1_FM_R3_KERNELS
  /* Only SixOp's own allocator supplies the disjoint scratch contract. */
  __attribute__((always_inline)) inline void RenderSixOp(
      const Parameters& parameters, float* temp, size_t size, bool last) {
#if FM1_FM_R3_KERNELS
    RenderCached<true>(parameters, temp, size, last);
#else
    float* buffers[4] = { temp, temp + size, temp + 2 * size, temp + 2 * size };
    RenderBlock<true, true>(parameters, buffers, size);
#endif
  }
#endif
#if !FM1_FM_R3_KERNELS
  inline void Render(
      const Parameters& parameters,
      float* buffers[4],
      size_t size
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
      , bool internal_disjoint = false
#endif
      ) {
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
    if (internal_disjoint) {
      RenderBlock<true>(parameters, buffers, size);
      return;
    }
#endif
    RenderBlock<false>(parameters, buffers, size);
  }
#endif

 private:
#if FM1_FM_R3_KERNELS
#ifdef FAST_OP_LEVEL_MODULATION
#error "the R3 block loop implements the exponential modulation only"
#endif

  static constexpr float Unmodulated() {
    // At zero depth, Pow2Fast<2>(-6.4f) has exponent -7.
    return 1.0f - Pow2Fraction2(7.0f - 6.4f) * (1.0f / 128.0f);
  }

  // Everything that holds from one block to the next, up to the pitch.
  __attribute__((noinline)) bool Prepare(
      const Parameters& parameters, size_t size) {
    if (dirty_ && Setup()) {
      // This prevents a CPU overrun, since there is not enough CPU to perform
      // both a patch setup and a full render in the time alloted for
      // a render. As a drawback, this causes a 0.5ms blank before a new
      // patch starts playing. But this is a clean blank, as opposed to a
      // glitchy overrun.
      return false;
    }
    if (!size) return false;
    BlockCache* const cache = &cache_;
    const float envelope_rate = float(size);
    // A true gate always advances an attack or decay stage. Releasing
    // first selects the last stage, so only one rate is used per block.
    const float envelope_scale = Pow2Fast<1>(8.0f * (parameters.gate
        ? 0.5f - parameters.envelope_control
        : -__builtin_fabsf(parameters.envelope_control - 0.3f)));
    cache->envelope_scale = envelope_scale;

    // Sample the note and velocity (used for scaling) only when a trigger
    // is received.
    const bool note_on = parameters.gate & !gate_;
    if (gate_ != parameters.gate) cache_.relink = true;
    gate_ = parameters.gate;
    if (__builtin_expect(note_on, 0)) {
      const float velocity = NormalizeVelocity(parameters.velocity);
#if FM1_SIX_OP_SCALING_REUSE
      uint32_t old_velocity_bits, velocity_bits, old_note_bits, note_bits;
      __builtin_memcpy(&old_velocity_bits, &normalized_velocity_, sizeof old_velocity_bits);
      __builtin_memcpy(&velocity_bits, &velocity, sizeof velocity_bits);
      __builtin_memcpy(&old_note_bits, &note_, sizeof old_note_bits);
      __builtin_memcpy(&note_bits, &parameters.note, sizeof note_bits);
      const bool same = old_velocity_bits == velocity_bits && old_note_bits == note_bits &&
          (velocity_bits & 0x7f800000u) != 0x7f800000u &&
          (note_bits & 0x7f800000u) != 0x7f800000u;
#if FM1_SIX_OP_SCALING_REUSE_TEST
      if (same && !scaling_dirty_) ++fm1_six_op_scaling_reuse_hits;
#endif
      /* Keep pre-existing patch/setup dirtiness even for identical keys. */
      if (!same) scaling_dirty_ = true;
#else
      scaling_dirty_ = true;
#endif
      normalized_velocity_ = velocity;
      note_ = parameters.note;
      // Reset operator phase if the patch requires it.
      if (patch_->reset_phase) {
        for (int i = 0; i < num_operators; ++i) {
          operator_[i].phase = 0;
        }
      }
    }

    if (__builtin_expect(scaling_dirty_, 0)) {
#pragma clang loop unroll(disable)
      for (int i = 0; i < num_operators; ++i) {
        const Patch::Operator& op = patch_->op[i];
        control_[i].rate = RateScaling(note_, op.rate_scaling);
        control_[i].key_offset =
            (KeyboardScaling(note_, op.keyboard_scaling) + normalized_velocity_ *
            float(op.velocity_sensitivity)) * 0.125f;
      }
      scaling_dirty_ = false;
    }

    // Only modulators receive brightness. Select the exact float bits
    // with the mask prepared alongside the patch's other constants.
    const float mod_brightness = (parameters.brightness - 0.5f) * 4.0f;
    uint32_t brightness_bits;
    __builtin_memcpy(&brightness_bits, &mod_brightness, sizeof brightness_bits);
    {
      // Keep the order of the envelope's own products.
#pragma clang fp reassociate(off)
      OperatorControl* c = control_;
#pragma clang loop unroll(disable)
      do {
        const uint32_t masked = brightness_bits & c->brightness_mask;
        float brightness;
        __builtin_memcpy(&brightness, &masked, sizeof brightness);
        c->offset =
            FiniteMin(c->key_offset + brightness, c->headroom);
        const float rate = envelope_rate * c->rate;
        c->step = c->envelope.Step(parameters.gate, rate, envelope_scale);
        ++c;
      } while (c != control_ + num_operators);
      cache->pitch_step = pitch_envelope_.Step(
          parameters.gate, envelope_rate, envelope_scale);
    }
    SetResting(parameters.gate, false, 0.0f);
    // No sum has these bits, so the first block sets the pitch.
    const uint32_t none = 0x7fffffffu;
    __builtin_memcpy(&cache->pitch_mod, &none, sizeof none);

    // A depth of 0 is marked by a negative zero, which also drops any
    // feedback. Its shortcut reads the last two samples back.
    const uint32_t feedback = patch_->feedback;
    const uint32_t scale_bits = feedback
        ? (118u + feedback) << 23 : size >= 2 ? 0x80000000u : 0u;
    RenderContext* const context = &cache->context;
    __builtin_memcpy(
        &context->feedback_scale, &scale_bits, sizeof scale_bits);
    context->feedback = feedback_state_;
    context->scale = 1.0f / envelope_rate;
    context->size = size;
    context->last_group = 4 * (int32_t(size) - kRenderGroup);
    context->pairs = fm1_sine_pairs;
    const RenderCall* const calls =
        &algorithms_->render_call(patch_->algorithm, 0);
    cache->calls = cache->last_calls = calls;
    if (FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH && scale_bits == 0x80000000u) {
      // An operator without feedback only has to leave its last two samples
      // to a later patch. Up to the last block, use the plain renderer.
      cache->calls = cache->direct;
#pragma clang loop unroll(disable)
      for (int i = 0; i < num_operators; ++i) {
        RenderCall call = calls[i];
        if (call.render_fn == &RenderOperators<1, 0, false>) {
          call.render_fn = &RenderOperators<1, -1, false>;
        }
        cache->direct[i] = call;
      }
    }
    cache->ready = true;
    return true;
  }

  // Link the operators whose envelope moves.
  __attribute__((noinline)) void Link(bool gate) {
    OperatorControl* first = NULL;
    OperatorControl* last = NULL;
    OperatorControl* c = control_ + num_operators;
#pragma clang loop unroll(disable)
    do {
      --c;
      if (!c->envelope.steady(gate)) {
        if (!first) last = c;
        c->next = first;
        first = c;
      }
    } while (c != control_);
    if (last) last->next = first;
    cache_.moving = first;
    cache_.relink = false;
  }

  // After a change of the controls or the modulation, set the amplitudes of
  // the operators whose envelope rests. SetLevels() has the same steps.
  __attribute__((noinline)) void SetResting(
      bool gate, bool modulate, float amp_mod) {
#pragma clang fp reassociate(off)
    OperatorControl* next = control_;
    const OperatorControl* const end = next + num_operators;
#pragma clang loop unroll(disable)
    do {
      OperatorControl* const c = next++;
      // One loop for both, not a copy of it for each. Step the pointer.
      __asm__("" : "+r"(modulate), "+r"(next));
      if (modulate) {
        const float sensitivity = c->amp_mod_sensitivity;
        if (sensitivity == 0.0f) continue;
        // At zero depth this is Unmodulated().
        c->level_mod = 1.0f -
            Pow2Fast<2>(6.4f * (sensitivity * amp_mod - 1.0f));
      }
      if (!c->envelope.steady(gate)) continue;
      float level = (c->envelope.resting_level() + c->offset) * c->level_mod;
      level += -14.0f;
      int32_t octave;
      __asm__("%0 = ftoi(%1) (floor)" : "=r"(octave) : "r"(level));
      level -= float(octave);
      float x = level * (0.3435f * kOperatorScale);
      x += 0.6565f * kOperatorScale;
      x *= level;
      x += kOperatorScale;
      int32_t bits;
      __builtin_memcpy(&bits, &x, sizeof bits);
      bits = static_cast<int32_t>(static_cast<uint32_t>(bits) +
          (static_cast<uint32_t>(octave) << 23));
      constexpr int32_t limit = kOperatorLimitBits;
      if (bits > limit) bits = limit;
      __builtin_memcpy(c->target, &bits, sizeof bits);
    } while (next != end);
  }

  // An envelope which is not in the middle of a linear segment.
  __attribute__((noinline)) float RenderPitch(bool gate) {
    return pitch_envelope_.Render(
        gate, float(cache_.context.size), cache_.envelope_scale,
        &cache_.pitch_step);
  }

  // Keep the registers of the moving stages out of the caller's loop.
  __attribute__((noinline)) float RenderLevel(OperatorControl* c, bool gate) {
    const float level = c->envelope.Render(
        gate, float(cache_.context.size) * c->rate, cache_.envelope_scale,
        &c->step);
    if (c->envelope.steady(gate)) cache_.relink = true;
    return level;
  }

  // Phase increments of all operators:
  //   uint32_t(min(max(f0 * ratio, -ratio), 2^31))
  // With nonnegative f0 only the intended frequency can be positive. A
  // negative ratio encodes a fixed frequency. The two candidates have
  // opposite signs, and the limit is positive, so signed comparisons of the
  // float words select the same values.
  __attribute__((always_inline)) inline void SetPitch(
      const Parameters& parameters, float pitch_mod) {
    cache_.pitch_mod = pitch_mod;
    float* target = targets_;
    const float semitones = parameters.note - 9.0f + pitch_mod * 12.0f;
    const float f0 = a0_ * (
        __builtin_expect(__builtin_fabsf(semitones) <= 120.0f, 1)
            ? stmlib::SemitonesToRatio(semitones)
            : stmlib::SemitonesToRatioSafe(semitones));
    static_assert(num_operators % 2 == 0, "two operators per iteration");
    const OperatorControl* c = control_;
    const OperatorControl* const end = c + num_operators;
    float ratio = c->ratio;
    do {
      float x;
#define FM1_R3_PITCH(store) \
      "%[x] = %[r] * %[f0] (f)" store "\n\t" \
      "%[c] = %[c] + %[size]\n\t" \
      "%[r] = %[r] ^ 0x80000000\n\t" \
      "%[x] = smax(%[x], %[r])  #\n\t" \
      "%[r] = [%[c]+0]\n\t" \
      "%[x] = smin(%[x], %[limit])\n\t" \
      "%[x] = ftou(%[x]) (trunc)\n\t"
      __asm__(FM1_R3_PITCH("")
              "[%[target]++=8] = %[x]\n\t"
              FM1_R3_PITCH("")
              "[%[target]++=8] = %[x]"
          : [x] "=&w"(x), [r] "+&w"(ratio), [c] "+&w"(c),
            [target] "+&w"(target)
          : [f0] "r"(f0), [limit] "r"(0.5f * kFrequencyScale),
            [size] "i"(sizeof(OperatorControl))
          : "memory", "cc");
#undef FM1_R3_PITCH
    } while (c != end);
  }

  // Advance all envelopes and convert their levels to amplitudes:
  //   level = min(Pow2Fast<2>(-14 + (envelope + offset) * level_mod), 4)
  //   amplitude = level * kOperatorScale
  // The coefficients of the polynomial carry kOperatorScale. As a power of two
  // it passes through every rounding, and the exponent stays in range for any
  // level above -112. Over notes -119 to 120 the largest key distance is
  // 233, so keyboard scaling can subtract at most 233 * 99 * 0.02677 / 8
  // octaves. Velocity subtracts less than 13 and brightness at most 2.
  // Together these leave even a silent envelope above -93.
  //
  // R3 can issue a short load or store beside an arithmetic instruction.
  // Load the next operator's envelope while converting this one's level. The
  // last one loads those of the first again.
  __attribute__((always_inline)) inline void SetLevels(bool gate) {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winvalid-offsetof"
    constexpr int kEnvelope = __builtin_offsetof(OperatorControl, envelope);
    static_assert(kEnvelope + OperatorEnvelope::LINEAR_SLOPE < 64,
                  "within reach of a short load");
#define FM1_R3_CONTROLS \
        [phase] "i"(kEnvelope + OperatorEnvelope::LINEAR_PHASE), \
        [start] "i"(kEnvelope + OperatorEnvelope::LINEAR_FROM), \
        [slope] "i"(kEnvelope + OperatorEnvelope::LINEAR_SLOPE), \
        [step] "i"(__builtin_offsetof(OperatorControl, step)), \
        [offset] "i"(__builtin_offsetof(OperatorControl, offset)), \
        [mod] "i"(__builtin_offsetof(OperatorControl, level_mod)), \
        [target] "i"(__builtin_offsetof(OperatorControl, target)), \
        [next] "i"(__builtin_offsetof(OperatorControl, next))
    // The registers of the asm statements. Without them the compiler spills
    // most of these around the calls, which are rare. The call keeps r4 to
    // r7, and returns its level in r0.
    OperatorControl* const first = cache_.moving;
    register OperatorControl* c __asm__("r4") = first;
    register float offset __asm__("r6");
    register int32_t phase __asm__("r7");
    register float level __asm__("r0");
    register float start __asm__("r1");
    register float slope __asm__("r2");
    // Produce the constants once. The compiler would do so in each step.
    float bias = -14.0f, c2 = 0.3435f * kOperatorScale;
    float c1 = 0.6565f * kOperatorScale, one = kOperatorScale;
    float four = 4.0f * kOperatorScale;
    __asm__("" : "+r"(bias), "+r"(c2), "+r"(c1), "+r"(one), "+r"(four));
    __asm__(
        "%[p] = [%[c]+%[phase]]\n\t"
        "%[o] = [%[c]+%[step]]\n\t"
        "%[s] = [%[c]+%[slope]]\n\t"
        "%[p] = %[p] + %[o] (f)  #\n\t"
        "%[b] = [%[c]+%[start]]"
        : [p] "=&w"(phase), [o] "=&w"(offset), [s] "=&w"(slope),
          [b] "=&w"(start)
        : [c] "w"(c), FM1_R3_CONTROLS : "memory", "cc");
    const auto set_level = [&]() __attribute__((always_inline)) {
      // Assume a linear segment, by far the most common state. The phase is
      // nonnegative: compare its bits to 1.0f.
      __asm__(
          "%[l] = %[p] * %[s] (f)  #\n\t"
          "%[o] = [%[c]+%[offset]]\n\t"
          "%[l] = %[l] + %[b] (f)  #\n\t"
          "%[s] = [%[c]+%[mod]]"
          : [l] "=&w"(level), [s] "+&w"(slope), [o] "=&w"(offset)
          : [p] "w"(phase), [b] "w"(start), [c] "w"(c), FM1_R3_CONTROLS
          : "memory", "cc");
      if (__builtin_expect(phase >= 0x3f800000, 0)) {
        level = RenderLevel(c, gate);
        // The common path writes the phase.
        phase = c->envelope.phase_bits();
        slope = c->level_mod;
      }
  register uint32_t* target __asm__("r3");
      register int32_t octave __asm__("r5");
      __asm__(
          "%[l] = %[l] + %[o] (f)  #\n\t"
          "[%[c]+%[phase]] = %[p]\n\t"
          "%[l] = %[l] * %[s] (f)  #\n\t"
          "%[t] = [%[c]+%[target]]\n\t"
          "%[l] = %[l] + %[bias] (f)  #\n\t"
          "%[c] = [%[c]+%[next]]\n\t"
          "%[i] = ftoi(%[l]) (floor)\n\t"
          "%[s] = itof(%[i])\n\t"
          "%[l] = %[l] - %[s] (f)\n\t"
          "%[s] = %[l] * %[c2] (f)  #\n\t"
          "%[p] = [%[c]+%[phase]]\n\t"
          "%[s] = %[s] + %[c1] (f)  #\n\t"
          "%[o] = [%[c]+%[step]]\n\t"
          "%[l] = %[l] * %[s] (f)  #\n\t"
          "%[s] = [%[c]+%[slope]]\n\t"
          "%[l] = %[l] + %[one] (f)  #\n\t"
          "%[b] = [%[c]+%[start]]\n\t"
          "%[i] = %[i] << 23\n\t"
          "%[l] = %[i] + %[l]\n\t"
          "%[l] = smin(%[l], %[four])\n\t"
          "%[p] = %[p] + %[o] (f)  #\n\t"
          "[%[t]+0] = %[l]"
          : [l] "+&w"(level), [o] "+&w"(offset), [p] "+&w"(phase),
            [s] "+&w"(slope), [b] "=&w"(start), [t] "=&w"(target),
            [i] "=&w"(octave), [c] "+&w"(c)
          : [bias] "r"(bias), [c2] "r"(c2), [c1] "r"(c1), [one] "r"(one),
            [four] "r"(four), FM1_R3_CONTROLS
          : "memory", "cc");
    };
#undef FM1_R3_CONTROLS
#pragma clang diagnostic pop
    do {
      set_level();
      if (__builtin_expect(c == first, 0)) break;
      set_level();
    } while (c != first);
  }

  // Only SixOpEngine calls this, with bounded keyboard and envelope controls:
  // no rate is negative. Without last, another block with the same patch
  // must follow before anything reads the feedback state.
  template<bool forward>
  __attribute__((always_inline)) inline void RenderCached(
      const Parameters& parameters,
      float* buses,
      size_t size,
      bool last) {
#pragma clang fp reassociate(off)
    static_assert(forward, "R3 has no other caller");
    if (__builtin_expect(!cache_.ready, 0) && !Prepare(parameters, size)) {
      return;
    }
    // Apply LFO and pitch envelope modulations.
    float pitch_mod;
    if (__builtin_expect(!pitch_envelope_.RenderLinear(
            cache_.pitch_step, &pitch_mod), 0)) {
      pitch_mod = RenderPitch(parameters.gate);
    }
    pitch_mod += parameters.pitch_mod;
    uint32_t pitch_bits, old_pitch_bits;
    __builtin_memcpy(&pitch_bits, &pitch_mod, sizeof pitch_bits);
    __builtin_memcpy(&old_pitch_bits, &cache_.pitch_mod, sizeof old_pitch_bits);
    if (__builtin_expect(pitch_bits != old_pitch_bits, 0)) {
      SetPitch(parameters, pitch_mod);
    }
    // Without any modulation the levels stay as they are.
    if (__builtin_expect(level_modulated_ != 0, 0) &&
        (parameters.amp_mod != 0.0f || level_modulated_ == 2)) {
      level_modulated_ = parameters.amp_mod != 0.0f ? 2 : 1;
      SetResting(parameters.gate, true, parameters.amp_mod);
    }
    if (__builtin_expect(cache_.relink, 0)) Link(parameters.gate);
    if (__builtin_expect(cache_.moving != NULL, 1)) SetLevels(parameters.gate);

    RenderContext* const context = &cache_.context;
    context->bus[0] = buses;
    context->bus[1] = buses + size;
    context->bus[2] = buses + 2 * size;
    #pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winvalid-offsetof"
    static_assert(__builtin_offsetof(Voice, targets_) ==
        __builtin_offsetof(Voice, operator_) + kTargetOffset,
        "layout used by the renderers");
#pragma clang diagnostic pop
    const RenderCall* const calls =
        __builtin_expect(last, 0) ? cache_.last_calls : cache_.calls;
    context->end = calls + num_operators;
    RenderCalls(operator_, calls, context);
  }
#else
  // Keep the allocator contract known when compiling the SixOp path.
  // The general entry point still takes the caller's disjointness flag.
  // Only SixOpEngine supplies bounded keyboard and envelope controls.
  // A generic caller can have disjoint buffers and still need the full
  // envelope update for a negative rate.
  template<bool internal_six, bool forward = false>
  __attribute__((always_inline)) inline void RenderBlock(
      const Parameters& parameters,
      float* buffers[4],
      size_t size) {
    // SixOpEngine (the only user) sets sustain only for an unpatched trigger,
    // which this firmware never produces (plaits_config.h).
    const bool sustain = false;
    if (__builtin_expect(dirty_, 0) && Setup()) {
      // This prevents a CPU overrun, since there is not enough CPU to perform
      // both a patch setup and a full render in the time alloted for
      // a render. As a drawback, this causes a 0.5ms blank before a new
      // patch starts playing. But this is a clean blank, as opposed to a
      // glitchy overrun.
      return;
    }
    
    const float envelope_rate = float(size);
    // A true gate always advances an attack or decay stage. Releasing
    // first selects the last stage, so only one rate is used per block.
    const float envelope_scale = parameters.gate
        ? Pow2Fast<1>((0.5f - parameters.envelope_control) * 8.0f)
        : Pow2Fast<1>(-__builtin_fabsf(parameters.envelope_control - 0.3f) * 8.0f);
    const float gate_duration = 1.5f * sample_rate_;
    const float envelope_sample = gate_duration * parameters.envelope_control;
    
    // Apply LFO and pitch envelope modulations.
    const float pitch_envelope = sustain
        ? pitch_envelope_.RenderAtSample(envelope_sample, gate_duration)
        : pitch_envelope_.Render<forward>(
              parameters.gate,
              envelope_rate,
              envelope_scale,
              envelope_scale);
    const float pitch_mod = pitch_envelope + parameters.pitch_mod;
    const float semitones = parameters.note - 9.0f + pitch_mod * 12.0f;
    const float f0 = a0_ * (
        __builtin_expect(__builtin_fabsf(semitones) <= 120.0f, 1)
            ? stmlib::SemitonesToRatio(semitones)
            : stmlib::SemitonesToRatioSafe(semitones));
    
    // Sample the note and velocity (used for scaling) only when a trigger
    // is received, or constantly when we are in free-running mode.
    const bool note_on = parameters.gate & !gate_;
    gate_ = parameters.gate;
    if (__builtin_expect(note_on || sustain, 0)) {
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
    if (__builtin_expect(note_on, 0) && patch_->reset_phase) {
      for (int i = 0; i < num_operators; ++i) {
        operator_[i].phase = 0;
      }
    }

    // The hint would change the scaling with relaxed floating point.
    if (scaling_dirty_) {
      for (int i = 0; i < num_operators; ++i) {
        const Patch::Operator& op = patch_->op[i];
        control_[i].rate = RateScaling(note_, op.rate_scaling);
        control_[i].key_offset =
            (KeyboardScaling(note_, op.keyboard_scaling) + normalized_velocity_ *
            float(op.velocity_sensitivity)) * 0.125f;
      }
      scaling_dirty_ = false;
    }

    // Only modulators receive brightness. Select the exact float bits
    // with the mask prepared alongside the patch's other constants.
    const float mod_brightness = (parameters.brightness - 0.5f) * 4.0f;
    uint32_t brightness_bits;
    __builtin_memcpy(&brightness_bits, &mod_brightness, sizeof brightness_bits);
    // Compute frequencies and amplitudes.
    constexpr int kAmplitudes = num_operators;
    float targets[kAmplitudes + num_operators];
    float* const f = targets;
    float* const a = f + kAmplitudes;
    for (int i = 0; i < num_operators; ++i) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // With nonnegative f0 only the intended term can be positive.
      // A negative ratio encodes a fixed frequency.
      f[i] = FiniteMax(f0 * control_[i].ratio, -control_[i].ratio);
#else
      f[i] = control_[i].ratio * (control_[i].ratio < 0.0f ? -one_hz_ : f0);
#endif

      const float rate_scaling = control_[i].rate;
      float level = sustain
          ? control_[i].envelope.RenderAtSample(envelope_sample, gate_duration)
          : control_[i].envelope.template Render<forward>(
                parameters.gate,
                envelope_rate * rate_scaling,
                envelope_scale,
                envelope_scale);
      const float key_offset = control_[i].key_offset;
      const uint32_t masked = brightness_bits & control_[i].brightness_mask;
      float brightness;
      __builtin_memcpy(&brightness, &masked, sizeof brightness);

      level += FiniteMin(
          key_offset + brightness,
          control_[i].headroom);
      
      const float sensitivity = control_[i].amp_mod_sensitivity;
#ifdef FAST_OP_LEVEL_MODULATION
      const float level_mod = 1.0f - sensitivity * parameters.amp_mod;
      a[i] = Pow2Fast<2>(-14.0f + level) * level_mod;
#else
      // At zero depth, Pow2Fast<2>(-6.4f) has exponent -7.
      constexpr float fraction = 7.0f - 6.4f;
      constexpr float unmodulated = 1.0f - Pow2Fraction2(fraction) * (1.0f / 128.0f);
      const float level_mod = __builtin_expect(sensitivity == 0.0f, 1) ||
          parameters.amp_mod == 0.0f
          ? unmodulated
          : 1.0f - Pow2Fast<2>(6.4f * (sensitivity * parameters.amp_mod - 1.0f));
      a[i] = Pow2Fast<2>(-14.0f + level * level_mod);
#endif  // FAST_LINEAR_AMPLITUDE_MODULATION
    }

    const int feedback = patch_->feedback;
    const auto* calls = &algorithms_->render_call(patch_->algorithm, 0);
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
    // A compiled call always has a renderer. Use null to disable the
    // shortcut, leaving just one identity test per dispatch.
    const RenderFn try_zero_feedback = internal_six && num_operators == 6 &&
        feedback == 0 && size == 24u ? &RenderOperators<1, 0, false> : nullptr;
#endif
    auto op = operator_;
    const auto* const end = op + num_operators;
    auto target = f;
    do {
      const auto& call = *calls;
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
      const bool rendered =
          __builtin_expect(call.render_fn == try_zero_feedback, 0) &&
          TryRenderFeedbackZero(op, target, target + kAmplitudes,
                                feedback_state_, buffers[call.output_index], size);
      if (!rendered)
#endif
      {
        (*call.render_fn)(
            op,
            target,
            target + num_operators,
            feedback_state_,
            feedback,
            buffers[call.input_index],
            buffers[call.output_index],
            size);
      }
      const int span = call.n;
      op += span;
      target += span;
      calls += span;
    } while (op != end);
  }
#endif  // FM1_FM_R3_KERNELS
  
  const Algorithms<num_operators>* algorithms_;
  float sample_rate_;
  float one_hz_;
  float a0_;  // Includes the quarter-rate factor used in RenderBlock.
  
  bool gate_;

  Operator operator_[num_operators];
#if FM1_FM_R3_KERNELS
  float targets_[2 * num_operators];  // Phase increment and amplitude of each.
#endif
  PitchEnvelope pitch_envelope_;
  
  float normalized_velocity_;
  float note_;

  // Walk the envelope and its block-rate controls with one pointer.
  struct OperatorControl {
    // On R3 a short load reaches the first 64 bytes, up to the slope of the
    // envelope.
    float ratio;  // First, for SetPitch().
    float headroom;
#if FM1_FM_R3_KERNELS
    float level_mod;
    float step;  // What a block adds to the phase of the envelope.
    float offset;  // From key, velocity and brightness.
    float* target;  // The amplitude for the renderers.
    // The operators whose level can change form a ring.
    OperatorControl* next;
#endif
    OperatorEnvelope envelope;
    float rate;
    float key_offset;
    float amp_mod_sensitivity;
    uint32_t brightness_mask;
  };
  OperatorControl control_[num_operators];
  bool scaling_dirty_;

  float feedback_state_[2];
  
  const Patch* patch_;
  
  bool dirty_;
#if FM1_FM_R3_KERNELS
  // 0 for a patch without a sensitive operator, 2 while an LFO moves the
  // levels, or else 1.
  uint8_t level_modulated_;

  BlockCache cache_;
#endif
  
  DISALLOW_COPY_AND_ASSIGN(Voice);
};

}  // namespace fm
  
}  // namespace plaits

#endif  // PLAITS_DSP_FM_VOICE_H_
