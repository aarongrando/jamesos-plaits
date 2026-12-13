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
  post_filter_.Init();
  post_state_1_ = post_state_2_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void ParticleEngine::Reset() {
  diffuser_.Reset();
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
  /* Convert the normalized-frequency-squared event probability back to the
   * 44.1 kHz event rate per second. */
  density *= kSampleRate * (1.0f / 44100.0f);

  const bool sync = parameters.trigger & TRIGGER_RISING_EDGE;
#if FM1_PARTICLE_FAST_RANDOM_GATE && 1
  const ParticleRandomGate random_gate = PrepareParticleRandomGate(density, sync);
#endif
  
#ifdef FM1_PARTICLE_HAS_RENDER_AUX_ONLY
  // OUT is the filtered and diffused impulses; AUX is the raw impulses. When
  // the caller reads only AUX, the filters and the diffuser are not run, and
  // they start from rest when OUT is read again.
  if (parameters.resume & ENGINE_SKIP_OUT) {
    for (int i = 0; i < kNumParticles; ++i) particle_[i].Init();
    post_state_1_ = post_state_2_ = 0.0f;
    diffuser_.Reset();
  }
  if (parameters.skip & ENGINE_SKIP_OUT) {
    fill(&aux[0], &aux[size], 0.0f);
    const float gain = 1.0f / density;
    uint32_t state = Random::state();
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep one copy of the AUX gate and its RNG state in the loop.
#pragma clang loop unroll(disable)
#endif
    for (int i = 0; i < kNumParticles; ++i) {
      particle_[i].RenderAuxOnly(random_gate, gain, aux, size, &state);
    }
    Random::Seed(state);
    return;
  }
#endif
  if (size == kBlockSize) {
    for (size_t i = 0; i < kBlockSize; ++i) out[i] = aux[i] = 0.0f;
  } else {
    fill(&out[0], &out[size], 0.0f);
    fill(&aux[0], &aux[size], 0.0f);
  }
  uint32_t local_random_state = Random::state();
  
  // Probe the leading run before computing parameters used only by
  // new impulses. Impulse-free blocks still advance every active filter.
  int i = 0;
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
  const bool can_render_tails = size == kBlockSize &&
      !random_gate.force_first_event && !random_gate.always &&
      !random_gate.disable;
  if (can_render_tails) {
    i = Particle::RenderTails<kNumParticles>(
        particle_, 0, random_gate.threshold, out, &local_random_state);
  }
#endif
  if (i < kNumParticles) {
    const float gain = 1.0f / density;
    float density_sqrt_for_gain = 0.0f;
    bool density_sqrt_ready = false;
    const float q_sqrt = SemitonesToRatio(parameters.morph >= 0.5f
        ? (parameters.morph - 0.5f) * 120.0f
        : 0.0f);
    const float q = 0.5f + q_sqrt * q_sqrt;
    const float spread = 48.0f * parameters.harmonics * parameters.harmonics;
    do {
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
          out,
          aux,
          size,
          &local_random_state);
      ++i;
#ifdef FM1_PARTICLE_HAS_TAIL_BLOCK
      if (can_render_tails && i < kNumParticles) {
        i = Particle::RenderTails<kNumParticles>(
            particle_, i, random_gate.threshold, out, &local_random_state);
      }
#endif
    } while (i < kNumParticles);
  }

  // With a fixed resonance and a cubic tangent approximation, compute
  // the coefficients directly and avoid maintaining a cache key.
  post_filter_.set_f_q_uncached<FREQUENCY_DIRTY>(FiniteMin(f0, 0.49f), 0.5f);
  {
    // Low-pass Svf on block-local coefficients and states: the members would
    // be reloaded every sample because the output buffer may alias them.
    const float g = post_filter_.g();
    const float r = post_filter_.r();
    const float h = post_filter_.h();
    float state_1 = post_state_1_;
    float state_2 = post_state_2_;
    float* p = out;
    size_t n = size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
    while (n--) {
      const float in = *p;
      const float hp = (in - r * state_1 - g * state_1 - state_2) * h;
      const float bp = g * hp + state_1;
      state_1 = g * hp + bp;
      const float lp = g * bp + state_2;
      state_2 = g * bp + lp;
      *p++ = lp;
    }
    if (__builtin_fabsf(state_1) < 1.0e-20f) state_1 = 0.0f;
    if (__builtin_fabsf(state_2) < 1.0e-20f) state_2 = 0.0f;
    post_state_1_ = state_1;
    post_state_2_ = state_2;
  }
  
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
