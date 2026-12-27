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
// Clocked noise processed by a filter.

#include "plaits/dsp/engine/particle_engine.h"

#include <algorithm>

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void ParticleEngine::Init(BufferAllocator* allocator) {
  for (int i = 0; i < kNumParticles; ++i) {
    particle_[i].Init();
  }
  diffuser_.Init(allocator->Allocate<uint16_t>(8192));
  post_state_1_ = post_state_2_ = 0.0f;
  steady = true;
}

PLAITS_COLD_INIT_ATTR void ParticleEngine::Reset() {
  diffuser_.Reset();
}

// Low-pass Svf on local coefficients and states: the members would be reloaded
// every sample because the output buffer may alias them. Kept apart from
// Render() so that the loop has the registers to itself.
__attribute__((noinline)) void ParticleEngine::RenderPostFilter(
    const Svf& filter, float* out, size_t size) {
  const float g = filter.g();
  const float r = filter.r();
  const float h = filter.h();
  float state_1 = post_state_1_;
  float state_2 = post_state_2_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  for (; size >= kBlockSize; size -= kBlockSize) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < kBlockSize; ++i) {
      out[i] = Svf::ProcessSample<FILTER_MODE_LOW_PASS>(
          out[i], r, g, h, state_1, state_2);
    }
    out += kBlockSize;
  }
#pragma clang loop unroll(disable)
#endif
  for (; size; --size, ++out) {
    *out = Svf::ProcessSample<FILTER_MODE_LOW_PASS>(
        *out, r, g, h, state_1, state_2);
  }
  post_state_1_ = state_1;
  post_state_2_ = state_2;
}

void ParticleEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = NoteToFrequency(parameters.note);
  const float density_sqrt = NoteToFrequency(
      60.0f + parameters.timbre * parameters.timbre * 72.0f);
  float density = density_sqrt * density_sqrt * (1.0f / kNumParticles);
#if !PLAITS_ORIGINAL_CLOCK
  // Experimental rates preserve the event rate of the JamesOS profile.
  density *= kSampleRate * (1.0f / 44100.0f);
#endif

  const bool sync = parameters.trigger & TRIGGER_RISING_EDGE;
  // The particles take turns drawing from the random sequence, and pick a new
  // cutoff at the first impulse of a block.
  const size_t block = parameters.in_blocks ? kBlockSize : size;
#if FM1_PARTICLE_FAST_RANDOM_GATE && 1
  const ParticleRandomGate random_gate = PrepareParticleRandomGate(density, sync);
#endif
  
  // Impulses accumulate into AUX, including when only OUT is requested.
  size_t cleared = 0;
  for (; size - cleared >= kBlockSize; cleared += kBlockSize) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t j = 0; j < kBlockSize; ++j) {
      out[cleared + j] = aux[cleared + j] = 0.0f;
    }
  }
  for (; cleared < size; ++cleared) out[cleared] = aux[cleared] = 0.0f;
  uint32_t local_random_state = Random::state();
  
  // Particle by particle and block by block. Blocks without an impulse only
  // let the filters ring, so consecutive ones are rendered in one stretch.
  // The parameters of new impulses are computed when the first one comes.
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
  const bool can_be_quiet = block == kBlockSize &&
      !random_gate.force_first_event && !random_gate.always &&
      !random_gate.disable;
#endif
  float gain = 0.0f;
  float density_sqrt_for_gain = 0.0f;
  bool density_sqrt_ready = false;
  float q = 0.0f;
  float spread = 0.0f;
  float* o = out;
  float* a = aux;
  size_t left = size;
  int i = 0;
  while (true) {
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
    if (can_be_quiet) {
      const size_t blocks_left = left / kBlockSize;
      const int limit = static_cast<int>(blocks_left) * kNumParticles - i;
      int quiet = Particle::SkipQuietBlocks(
          limit, random_gate.threshold, &local_random_state);
      // A run with no events can ring straight to the end of the buffer.
      if (i == 0 && quiet && quiet == limit) {
        Particle::RenderTails(particle_, kNumParticles, o, blocks_left);
        break;
      }
      while (quiet) {
        // Only whole blocks can share a tail pass. A partial block
        // either finishes the current mix or ends at the next event.
        const int particles = min(quiet, kNumParticles - i);
        const int blocks = particles == kNumParticles
            ? quiet / kNumParticles : 1;
        Particle::RenderTails(&particle_[i], particles, o, blocks);
        quiet -= particles * blocks;
        i += particles;
        if (i == kNumParticles) {
          i = 0;
          o += blocks * kBlockSize;
          a += blocks * kBlockSize;
          left -= blocks * kBlockSize;
        }
      }
      if (!left) break;
    }
#endif
    if (gain == 0.0f) {
      gain = 1.0f / density;
      const float q_sqrt = SemitonesToRatio(parameters.morph >= 0.5f
          ? (parameters.morph - 0.5f) * 120.0f
          : 0.0f);
      q = 0.5f + q_sqrt * q_sqrt;
      spread = 48.0f * parameters.harmonics * parameters.harmonics;
    }
    particle_[i].Render(
#if FM1_PARTICLE_FAST_RANDOM_GATE && 1
        random_gate,
#else
        sync,
        density,
#endif
        &density_sqrt_for_gain,
        &density_sqrt_ready,
        gain,
        f0,
        spread,
        q,
        o,
        a,
        block,
        &local_random_state);
    if (++i == kNumParticles) {
      i = 0;
      o += block;
      a += block;
      left -= block;
      if (!left) break;
    }
  }

  // With a fixed resonance and a cubic tangent approximation, compute
  // the coefficients directly and avoid maintaining a cache key.
  Svf post_filter;
  post_filter.set_f_q_uncached<FREQUENCY_DIRTY>(FiniteMin(f0, 0.49f), 0.5f);
  RenderPostFilter(post_filter, out, size);

  const float raw_diffusion_sqrt = 2.0f * __builtin_fabsf(parameters.morph - 0.5f);
  const float raw_diffusion = raw_diffusion_sqrt * raw_diffusion_sqrt;
  const float diffusion = parameters.morph < 0.5f
      ? raw_diffusion
      : 0.0f;
  diffuser_.Process(
      0.8f * diffusion * diffusion,
      0.5f * diffusion + 0.25f,
      out,
      size);
  Random::Seed(local_random_state);
}

}  // namespace plaits
