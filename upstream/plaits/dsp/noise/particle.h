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
    r_ = g_ = h_ = 0.0f;
    state_1_ = state_2_ = 0.0f;
  }
  
#if FM1_PARTICLE_FAST_RANDOM_GATE && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
#define FM1_PARTICLE_HAS_TAIL_BLOCK 1
  // A block of a particle is quiet when none of its draws makes an impulse.
  // Take the draws of up to `limit` such blocks, in the order in which the
  // particles share the random sequence. The first event leaves the sequence
  // at the start of its block for Render(), which replays it.
  static inline __attribute__((always_inline)) int SkipQuietBlocks(
      int limit, uint32_t threshold, uint32_t* random_state) {
    uint32_t rng = *random_state;
    int quiet = 0;
    // Scan one block. A block with an event leaves the sequence at its start.
    const auto scan = [&]() __attribute__((always_inline)) {
      uint32_t next = rng;
      uint32_t lowest = ParticleRandomWord(&next);
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 1; i < kBlockSize; ++i) {
        lowest = std::min(lowest, ParticleRandomWord(&next));
      }
      if (lowest <= threshold) return false;
      // Render also draws once after the final sample.
      ParticleRandomWord(&next);
      rng = next;
      ++quiet;
      return true;
    };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Two copies of the scan share one loop branch.
    while (quiet < limit && scan() && quiet < limit && scan()) { }
#else
    while (quiet < limit && scan()) { }
#endif
    *random_state = rng;
    return quiet;
  }

  // Add the ringing of consecutive particles over quiet blocks. Kept apart
  // from the engine so that both integrators fit in registers.
  static __attribute__((noinline)) void RenderTails(
      Particle* particle, int count, float* out, size_t blocks) {
    const Particle* const end = particle + count;
    do {
      if (__builtin_expect(particle->pre_gain_ != 0.0f, 1)) {
        particle->RenderTail(out, blocks);
      }
    } while (++particle != end);
  }

  inline __attribute__((always_inline)) void RenderTail(
      float* __restrict out, size_t blocks) {
    float s1 = state_1_, s2 = state_2_;
    const float r = r_, g = g_, h = h_;
    do {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 0; i < kBlockSize; ++i) {
        out[i] += Ring(r, g, h, s1, s2);
      }
      out += kBlockSize;
    } while (--blocks);
    StoreState(s1, s2);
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
    // Keep the filter and random state local across the sample loop.
    float r = r_, g = g_, h = h_;
    float state_1 = state_1_;
    float state_2 = state_2_;
    float pre_gain = pre_gain_;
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
          r = r_ = filter.r();
          g = g_ = filter.g();
          h = h_ = filter.h();
          // Keep the cutoff constant for this whole block.
          can_radomize_frequency = false;
        }
      }
      *aux++ += s;
      if (pre_gain != 0.0f) {
        *out += BandPass(pre_gain * s, r, g, h, state_1, state_2);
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

 private:
  inline void StoreState(float state_1, float state_2) {
    if (__builtin_expect(state_1 == 0.0f, 0) && state_2 == 0.0f) {
      pre_gain_ = 0.0f;
    }
    state_1_ = state_1;
    state_2_ = state_2;
  }

#if FM1_PARTICLE_FAST_RANDOM_GATE && 1 && \
    1 && 1 && \
    1 && FM1_PARTICLE_EXACT_RANDOM_GATE_THRESHOLD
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
    const float r = r_, g = g_, h = h_;
    float state_1 = state_1_;
    float state_2 = state_2_;
    uint32_t state = *rng;
    while (size && (state | gate.disable) > gate.threshold) {
      *out++ += Ring(r, g, h, state_1, state_2);
      ParticleRandomWord(&state);
      --size;
    }
    *rng = state;
    state_1_ = state_1;
    state_2_ = state_2;
    return size;
  }
#endif

  // Use the same two integrators for an impulse and for its tail.
  // Even a small change to the state feeds back through the diffuser.
  static inline float BandPass(
      float in, float r, float g, float h, float& s1, float& s2) {
    return stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_BAND_PASS>(
        in, r, g, h, s1, s2);
  }

  // BandPass() without an input. Rounding to nearest is symmetric, so the
  // high-pass sum can be formed with the opposite sign and subtracted later.
  // Every intermediate has the same magnitude as in ProcessSample().
  static inline __attribute__((always_inline)) float Ring(
      float r, float g, float h, float& s1, float& s2) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
    const float ghp = g * ((r * s1 + g * s1 + s2) * h);
    const float bp = s1 - ghp;
    s1 = bp - ghp;
    const float gbp = g * bp;
    s2 = gbp + (gbp + s2);
    return bp;
#else
    return BandPass(0.0f, r, g, h, s1, s2);
#endif
  }

  float pre_gain_;
  float r_, g_, h_;
  float state_1_, state_2_;

  DISALLOW_COPY_AND_ASSIGN(Particle);
};

}  // namespace plaits

#endif  // PLAITS_DSP_NOISE_PARTICLE_H_
