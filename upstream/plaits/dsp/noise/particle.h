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
// Random impulse train processed by a resonant filter.

#ifndef PLAITS_DSP_NOISE_PARTICLE_H_
#define PLAITS_DSP_NOISE_PARTICLE_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/utils/random.h"
#include "plaits_config.h"
#include "plaits/dsp/dsp.h"


#ifndef FM1_PARTICLE_FAST_RANDOM_GATE
#define FM1_PARTICLE_FAST_RANDOM_GATE 1
#endif


#ifndef FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
#define FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD 1
#endif
#if FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD != 0 && \
    FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD != 1
#error "FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD must be 0 or 1"
#endif




#if !1 || !1 || \
    !FM1_PARTICLE_FAST_RANDOM_GATE || !1
#error "Particle block-local state requires the fast band-pass, local RNG and shared gate paths"
#endif

namespace plaits {

inline float ParticleRandomFloat() {
  return stmlib::Random::GetFloat();
}

/* Same LCG as Random::GetWord(), but advances a caller-owned state so a
 * ParticleEngine render only selects its per-core stream at its boundaries. */
inline uint32_t ParticleRandomWord(uint32_t* state) {
  *state = *state * 1664525L + 1013904223L;
  return *state;
}

inline float ParticleRandomFloat(uint32_t* state) {
  return static_cast<float>(ParticleRandomWord(state)) / 4294967296.0f;
}

inline float ParticleInverseSqrtGain(float x) {
  return 0.5f / stmlib::Sqrt(x);
}

#if FM1_PARTICLE_FAST_RANDOM_GATE
inline float ParticleRandomFloatFromWord(uint32_t word) {
  return static_cast<float>(word) / 4294967296.0f;
}
#endif

#if FM1_PARTICLE_FAST_RANDOM_GATE && \
    FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
/* Return the exact largest RNG word for which Random::GetFloat() <= density.
 * Positive integer-to-binary32 conversion rounds ties to even. Below 2^24,
 * every integer is exactly representable; above it, the largest accepted
 * word extends to the upper midpoint of density * 2^32, including the tie
 * only when that float's significand is even. Invalid/out-of-range densities
 * produce no random event; densities >= 1 are handled by the caller. */
inline bool ParticleRandomGateThreshold(float density, uint32_t* threshold) {
  static_assert(sizeof(float) == sizeof(uint32_t),
                "particle gate threshold requires binary32 floats");
  if (!(density >= 0.0f && density < 1.0f)) return false;

  const float scaled_density = density * 4294967296.0f;
  uint32_t scaled_bits;
  __builtin_memcpy(&scaled_bits, &scaled_density, sizeof(scaled_bits));
  const uint32_t exponent = (scaled_bits >> 23) & 0xffu;
  uint32_t max_word = static_cast<uint32_t>(scaled_density);
  if (exponent >= 151u) {
    const uint32_t half_ulp = 1u << (exponent - 151u);
    max_word += half_ulp - (scaled_bits & 1u);
  }
  *threshold = max_word;
  return true;
}
#endif

#if FM1_PARTICLE_FAST_RANDOM_GATE && 1
struct ParticleRandomGate {
  float density;
  uint32_t threshold;
  uint32_t disable;
  bool always;
  bool force_first_event;
};

inline ParticleRandomGate PrepareParticleRandomGate(float density, bool sync) {
  ParticleRandomGate gate;
  gate.density = density;
  gate.always = density >= 1.0f;
  gate.threshold = 0u;
#if FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
  const bool threshold_valid = gate.always ||
      ParticleRandomGateThreshold(density, &gate.threshold);
  gate.disable = threshold_valid ? 0u : 1u;
  gate.force_first_event = sync && density == density;
#else
  if (!gate.always)
    gate.threshold = static_cast<uint32_t>(density * 4294967296.0f);
  gate.disable = 0u;
  gate.force_first_event = sync;
#endif
  return gate;
}
#endif

class Particle {
 public:
  Particle() { }
  ~Particle() { }

  inline void Init() {
    pre_gain_ = 0.0f;
    r_plus_g_ = two_g_ = h_ = 0.0f;
    state_1_ = state_2_ = 0.0f;
    ringing_ = false;
  }
  
#if FM1_PARTICLE_FAST_RANDOM_GATE && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
#define FM1_PARTICLE_HAS_TAIL_BLOCK 1
  // Scan consecutive impulse-free voices together. The first event
  // leaves the stream at the start of that voice for the regular path.
  template<int num_particles>
  __attribute__((noinline)) static int RenderTails(
      Particle* particles, int i, uint32_t threshold,
      float* __restrict out, uint32_t* __restrict local_random_state) {
    uint32_t rng = *local_random_state;
    while (i < num_particles &&
           particles[i].TryRenderTailBlock(threshold, out, &rng)) {
      ++i;
    }
    *local_random_state = rng;
    return i;
  }

  // Probe one ordinary block before touching the filter or the shared RNG.
  // On the first impulse, Render must replay from the original word because
  // randomizing the cutoff consumes another draw. Keep this loop separate
  // from the engine so both integrators fit in registers.
  __attribute__((always_inline)) bool TryRenderTailBlock(
      uint32_t threshold, float* __restrict out,
      uint32_t* __restrict local_random_state) {
    // One branch for three consecutive draws. A failure discards all
    // speculative draws so the impulse path sees the original stream.
    const size_t group = 3;
    static_assert(kBlockSize % group == 0, "incomplete particle gate group");
    uint32_t rng = *local_random_state;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t i = 0; i < kBlockSize; i += group) {
      uint32_t lowest = ParticleRandomWord(&rng);
#pragma clang loop unroll(full)
      for (size_t j = 1; j < group; ++j) {
        lowest = std::min(lowest, ParticleRandomWord(&rng));
      }
      if (lowest <= threshold) return false;
    }
    // Render also draws once after the final sample.
    *local_random_state = ParticleRandomWord(&rng);
    if (pre_gain_ == 0.0f) return true;
    if (!ringing_) BeginRinging();
    float y = state_1_;
    float d = state_2_;
    const float damping = damping_;
    const float stiffness = stiffness_;
#if defined(__clang__)
#pragma clang loop unroll_count(12)
#endif
    for (size_t i = 0; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      out[i] += y;
      y += d;
      d -= d * damping + y * stiffness;
    }
    // Six filters below this level add up to a twentieth of a 16-bit step.
    const float quiet = 1.0e-7f;
    if (__builtin_fabsf(y) < quiet && d * d < stiffness * (quiet * quiet)) {
      y = d = 0.0f;
      pre_gain_ = 0.0f;
      ringing_ = false;
    }
    state_1_ = y;
    state_2_ = d;
    return true;
  }
#endif

  inline void Render(
#if FM1_PARTICLE_FAST_RANDOM_GATE && 1
      const ParticleRandomGate& random_gate,
#else
      bool sync,
      float density,
#endif
      float* density_sqrt_cache,
      bool* density_sqrt_ready,
      float gain,
      float frequency,
      float spread,
      float q,
      float* out,
      float* aux,
      size_t size
      , uint32_t* local_random_state
      ) {
#if FM1_PARTICLE_FAST_RANDOM_GATE
    uint32_t random_word = ParticleRandomWord(local_random_state);
    const float density = random_gate.density;
    const bool density_always_triggers = random_gate.always;
    const uint32_t density_threshold = random_gate.threshold;
    const uint32_t density_gate_disable = random_gate.disable;
    random_word |= density_gate_disable;
    bool force_first_event = random_gate.force_first_event;
#else
    float u = ParticleRandomFloat(local_random_state);
    if (sync) {
      u = density;
    }
#endif
    bool can_radomize_frequency = true;
    // The filter's band-pass path uses the same two products twice to advance
    // its TPT integrator states. Cache the equivalent grouped coefficients for
    // this render block and refresh them only when the randomized cutoff is
    // installed.
    float bp_r_plus_g = r_plus_g_;
    float bp_two_g = two_g_;
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
    if (ringing_) EndRinging();
#endif
    // Block-local copies: the filter integrators, pre-gain, filter divisor and
    // random state stay in registers for the sample loop. Writing them
    // through members would be reloaded and stored every sample because the
    // output pointers may alias them.
    float state_1 = state_1_;
    float state_2 = state_2_;
    float pre_gain = pre_gain_;
    float filter_h = h_;
    uint32_t rng = *local_random_state;
    while (size) {
#if 1 && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
      // Samples without an impulse, in their original RNG order: run them in
      // a tight loop that needs no event bookkeeping. Even a silent final
      // frame must draw the next word.
      if (!force_first_event && !density_always_triggers &&
          random_word > density_threshold) {
        const size_t frames = size;
        if (pre_gain != 0.0f) {
          state_1_ = state_1;
          state_2_ = state_2;
          size = RenderTailUntilEvent(out, size, random_gate, &rng);
          random_word = rng | density_gate_disable;
          state_1 = state_1_;
          state_2 = state_2_;
        } else {
          do {
            random_word = ParticleRandomWord(&rng) | density_gate_disable;
          } while (--size && random_word > density_threshold);
        }
        const size_t quiet = frames - size;
        out += quiet;
        aux += quiet;
        if (!size) {
          break;
        }
      }
#endif
      --size;
      float s = 0.0f;
#if FM1_PARTICLE_FAST_RANDOM_GATE
      const bool event = force_first_event || density_always_triggers ||
          random_word <= density_threshold;
      if (event) {
        const float u = force_first_event
            ? density : ParticleRandomFloatFromWord(random_word);
#else
      if (u <= density) {
#endif
        s = u * gain;
        if (can_radomize_frequency) {
          const float u = 2.0f * ParticleRandomFloat(&rng) - 1.0f;
          const float f = std::min(
              stmlib::SemitonesToRatio(spread * u) * frequency,
              0.25f);
          if (!*density_sqrt_ready) {
            *density_sqrt_cache = stmlib::Sqrt(density);
            *density_sqrt_ready = true;
          }
          pre_gain = ParticleInverseSqrtGain(
              q * f * *density_sqrt_cache);
          // Cutoff is randomized only at the first impulse of a block.
          // Carry just the derived coefficients between events.
          stmlib::Svf filter;
          filter.set_f_q_uncached<stmlib::FREQUENCY_DIRTY>(f, q);
          r_plus_g_ = filter.r() + filter.g();
          two_g_ = 2.0f * filter.g();
          h_ = filter.h();
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
          // Match the R3 zero-input path's two rounded products.
          // An inactive voice skips both gains until its first impulse.
          tail_gain_ = -two_g_ * h_;
          damping_ = -tail_gain_ * filter.r();
          stiffness_ = -two_g_ * tail_gain_;
#endif
          bp_r_plus_g = r_plus_g_;
          bp_two_g = two_g_;
          filter_h = h_;
          // Keep the cutoff constant for this whole block.
          can_radomize_frequency = false;
        }
      }
      *aux++ += s;
      if (pre_gain != 0.0f) {
        *out += BandPassReduced(pre_gain * s, bp_r_plus_g, bp_two_g, filter_h,
                                &state_1, &state_2);
      }
      ++out;
#if FM1_PARTICLE_FAST_RANDOM_GATE
      force_first_event = false;
      random_word = ParticleRandomWord(&rng);
#if FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
      random_word |= density_gate_disable;
#endif
#else
      u = ParticleRandomFloat(local_random_state);
#endif
    }
    *local_random_state = rng;
    pre_gain_ = pre_gain;
    StoreState(state_1, state_2);
  }
 
#if FM1_PARTICLE_FAST_RANDOM_GATE && 1 && \
    1 && 1 && \
    1 && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
#define FM1_PARTICLE_HAS_RENDER_AUX_ONLY 1
  // Render() for a caller that reads only AUX (the raw impulses): the same
  // events, impulse values and random draws in the same order, without the
  // band-pass filter that feeds OUT. The filter is left as it was; Init() it
  // before OUT is rendered again.
  inline void RenderAuxOnly(
      const ParticleRandomGate& random_gate,
      float gain,
      float* aux,
      size_t size,
      uint32_t* local_random_state) {
    uint32_t rng = *local_random_state;
    uint32_t random_word = ParticleRandomWord(&rng) | random_gate.disable;
    bool force_first_event = random_gate.force_first_event;
    bool can_radomize_frequency = true;
    while (size--) {
      if (force_first_event || random_gate.always ||
          random_word <= random_gate.threshold) {
        const float u = force_first_event
            ? random_gate.density : ParticleRandomFloatFromWord(random_word);
        *aux += u * gain;
        if (can_radomize_frequency) {
          // The draw that picks this block's filter cutoff.
          (void)ParticleRandomFloat(&rng);
          can_radomize_frequency = false;
        }
        force_first_event = false;
      }
      ++aux;
      random_word = ParticleRandomWord(&rng) | random_gate.disable;
    }
    *local_random_state = rng;
  }
#endif

 private:
  inline void StoreState(float state_1, float state_2) {
    const bool tiny_1 = __builtin_fabsf(state_1) < 1.0e-20f;
    const bool tiny_2 = __builtin_fabsf(state_2) < 1.0e-20f;
    if (__builtin_expect(tiny_1 || tiny_2, 0)) {
      if (tiny_1) state_1 = 0.0f;
      if (tiny_2) state_2 = 0.0f;
      if (tiny_1 && tiny_2) pre_gain_ = 0.0f;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }

#if FM1_PARTICLE_FAST_RANDOM_GATE && 1 && \
    1 && 1 && \
    1 && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
  // Without an impulse the band-pass output y is a damped oscillation. It is
  // the same sequence as a mass on a spring: y moves by d in each frame, then
  // d loses a share to the damping and a share of y to the spring. While the
  // filter rings, state_1_ holds the next y and state_2_ the d after it.
  inline void BeginRinging() {
    const float t = state_2_ + state_1_ * r_plus_g_;
    const float y = state_1_ + t * (0.5f * tail_gain_);
    state_1_ = y;
    state_2_ = t * tail_gain_ * h_ - y * (0.5f * stiffness_);
    ringing_ = true;
  }

  inline void EndRinging() {
    const float y = state_1_;
    const float t = (state_2_ + y * (0.5f * stiffness_)) / (tail_gain_ * h_);
    state_1_ = y - t * (0.5f * tail_gain_);
    state_2_ = t - state_1_ * r_plus_g_;
    ringing_ = false;
  }

  // The impulse-free SVF uses the same two rounded products in the quiet
  // intervals between the impulses of a block.
  static inline float TailSample(
      float r_plus_g, float two_g, float gain, float half_gain,
      float* state_1, float* state_2) {
    const float t = *state_2 + *state_1 * r_plus_g;
    const float bp = *state_1 + t * half_gain;
    *state_1 += t * gain;
    *state_2 += bp * two_g;
    return bp;
  }
#endif

  // The independent mix buffer lets both integrators stay in registers.
  // Each word is the current RNG state with gate.disable applied. Inline
  // short runs on R3 so the impulse path can share the same state.
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
  __attribute__((always_inline))
#else
  __attribute__((noinline))
#endif
  size_t RenderTailUntilEvent(
      float* __restrict out, size_t size,
      const ParticleRandomGate& gate, uint32_t* rng) {
    const float r_plus_g = r_plus_g_;
    const float two_g = two_g_;
    float state_1 = state_1_;
    float state_2 = state_2_;
    uint32_t state = *rng;
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
    const float gain = tail_gain_;
    const float half_gain = 0.5f * tail_gain_;
#pragma clang loop unroll(disable)
#else
    // Retain the same contraction choices as the impulse path.
    static const volatile float silence = 0.0f;
    const float zero_input = silence;
    const float filter_h = h_;
#endif
    while (size && (state | gate.disable) > gate.threshold) {
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
      const float bp = TailSample(
          r_plus_g, two_g, gain, half_gain, &state_1, &state_2);
      *out++ += bp;
#else
      *out++ += BandPassReduced(zero_input, r_plus_g, two_g, filter_h,
                                &state_1, &state_2);
#endif
      ParticleRandomWord(&state);
      --size;
    }
    *rng = state;
    state_1_ = state_1;
    state_2_ = state_2;
    return size;
  }
#endif

  // Svf::ProcessBandPassReduced on caller-held integrator states.
  static inline float BandPassReduced(
      float in, float r_plus_g, float two_g, float h,
      float* state_1_io, float* state_2_io) {
    const float state_1 = *state_1_io;
    const float state_2 = *state_2_io;
    const float hp = (in - r_plus_g * state_1 - state_2) * h;
    const float twice_ghp = two_g * hp;
    const float bp = 0.5f * twice_ghp + state_1;
    *state_1_io = state_1 + twice_ghp;
    *state_2_io = state_2 + two_g * bp;
    return bp;
  }

  float pre_gain_;
  float r_plus_g_;
  float two_g_;
  float h_;
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
  float tail_gain_;
  float damping_;
  float stiffness_;
#endif
  float state_1_;
  float state_2_;
  bool ringing_;
  
  DISALLOW_COPY_AND_ASSIGN(Particle);
};

}  // namespace plaits

#endif  // PLAITS_DSP_NOISE_PARTICLE_H_
