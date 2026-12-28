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
#include <cstring>

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void ParticleEngine::Init(BufferAllocator* allocator) {
  memset(&ring_, 0, sizeof(ring_));
  diffuser_.Init(allocator->Allocate<uint16_t>(8192));
  // No parameter takes this value.
  note_ = timbre_ = morph_ = 1.0e9f;
  steady = true;
}

PLAITS_COLD_INIT_ATTR void ParticleEngine::Reset() {
  diffuser_.Reset();
}

// Take the draws of a block from particle `first` on. The impulses accumulate
// into AUX, including when only OUT is requested.
__attribute__((noinline)) void ParticleEngine::Draw(
    const EngineParameters& parameters,
    int first,
    bool sync,
    size_t size,
    float* aux,
    uint32_t* random_state,
    Strikes* strikes) {
  // The parameters of new impulses.
  const float f0 = NoteToFrequency(note_);
  const float gain = 1.0f / density_;
  const float density_sqrt = Sqrt(density_);
  const float q_sqrt = SemitonesToRatio(parameters.morph >= 0.5f
      ? (parameters.morph - 0.5f) * 120.0f
      : 0.0f);
  const float q = 0.5f + q_sqrt * q_sqrt;
  const float spread = 48.0f * parameters.harmonics * parameters.harmonics;

#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  for (size_t i = 0; i < size; ++i) aux[i] = 0.0f;
  strikes->left = size;
  strikes->any = 0;
  float* impulse = strikes->impulse;
  uint32_t state = *random_state;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  for (int i = 0; i < kNumParticles; ++i) {
    auto& p = strikes->particle[i];
    p.frames = 0;
    if (i < first) continue;
    p.next = impulse;
    uint32_t word = ParticleRandomWord(&state);
    for (size_t j = 0; j < size; ++j) {
      const bool forced = sync && j == 0;
      if (__builtin_expect(forced || (word | gate_.fixed) <= gate_.threshold, 0)) {
        const float s = (forced
            ? density_ : ParticleRandomFloatFromWord(word)) * gain;
        if (!p.frames) {
          // Cutoff is randomized only at the first impulse of a block.
          const float u = 2.0f * ParticleRandomFloat(&state) - 1.0f;
          const float f = min(SemitonesToRatio(spread * u) * f0, 0.25f);
          p.pre_gain = ParticleInverseSqrtGain(q * f * density_sqrt);
          Svf filter;
          filter.set_f_q_uncached<FREQUENCY_DIRTY>(f, q);
          p.r = filter.r();
          p.g = filter.g();
          p.h = filter.h();
        }
        p.frames |= 1u << j;
        aux[j] += s;
        *impulse++ = s;
      }
      // Even the final frame draws the next word.
      word = ParticleRandomWord(&state);
    }
    strikes->any |= p.frames;
  }
  *random_state = state;
}

__attribute__((noinline)) float ParticleEngine::RenderStruckFrame(
    Strikes* strikes) {
  uint32_t struck = 0;
  float in[kNumParticles];
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  for (int i = 0; i < kNumParticles; ++i) {
    auto& p = strikes->particle[i];
    if (p.frames & 1u) {
      ParticleRing::Resonator& resonator = ring_.resonator[i];
      resonator.r = p.r;
      resonator.g = p.g;
      resonator.h = p.h;
      in[i] = p.pre_gain * *p.next++;
      struck |= 1u << i;
    }
    p.frames >>= 1;
  }
  strikes->any >>= 1;
  --strikes->left;
  return ring_.RenderFrame(struck, in);
}

void ParticleEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  RenderParticles(parameters, out, aux, size);
}

bool ParticleEngine::RenderParticles(
    const EngineParameters& parameters, float* out, float* aux, size_t size) {
  float* const start = aux;
  if (__builtin_expect(parameters.note != note_, 0)) {
    note_ = parameters.note;
    // With a fixed resonance and a cubic tangent approximation, compute
    // the coefficients directly.
    Svf filter;
    filter.set_f_q_uncached<FREQUENCY_DIRTY>(
        FiniteMin(NoteToFrequency(note_), 0.49f), 0.5f);
    ring_.low_pass.g = filter.g();
    ring_.low_pass.r = filter.r();
    ring_.low_pass.h = filter.h();
  }
  if (__builtin_expect(parameters.timbre != timbre_, 0)) {
    timbre_ = parameters.timbre;
    const float density_sqrt = NoteToFrequency(
        60.0f + timbre_ * timbre_ * 72.0f);
    float density = density_sqrt * density_sqrt * (1.0f / kNumParticles);
#if !PLAITS_ORIGINAL_CLOCK
    // Experimental rates preserve the event rate of the JamesOS profile.
    density *= kSampleRate * (1.0f / 44100.0f);
#endif
    density_ = density;
    gate_ = PrepareParticleRandomGate(density);
  }
  if (__builtin_expect(parameters.morph != morph_, 0)) {
    morph_ = parameters.morph;
    const float raw_diffusion_sqrt = 2.0f * __builtin_fabsf(morph_ - 0.5f);
    const float raw_diffusion = raw_diffusion_sqrt * raw_diffusion_sqrt;
    const float diffusion = morph_ < 0.5f ? raw_diffusion : 0.0f;
    diffuser_.set_mix(0.8f * diffusion * diffusion, 0.5f * diffusion + 0.25f);
  }

  const bool sync =
      (parameters.trigger & TRIGGER_RISING_EDGE) && density_ == density_;
  // The particles take turns drawing from the random sequence, and pick a new
  // cutoff at the first impulse of a block.
  const size_t block = parameters.in_blocks ? kBlockSize : size;
  const bool can_be_quiet = block == kBlockSize && !sync && !gate_.fixed;
  uint32_t random_state = Random::state();

  // Without an impulse the filters only ring. Render such blocks, and the
  // frames between two impulses of a block, in one stretch.
  const size_t unit = ParticleRing::kFrames;
  float* o = out;
  size_t left = size;
  Strikes strikes;
  strikes.left = 0;
  do {
    size_t units = 0;
    if (strikes.left) {
      *o++ = RenderStruckFrame(&strikes);
    } else {
      int first = 0;
      if (can_be_quiet) {
        static_assert(kNumParticles / 2 * 4 == kBlockSize, "4 frames a pair");
        const size_t limit = left / 4;
        const size_t pairs = SkipQuietPairs(
            limit, gate_.threshold, &random_state, aux);
        if (__builtin_expect(pairs == limit, 1)) {
          units = left / unit;
          left = 0;
        } else {
          const size_t quiet = pairs * 4 / kBlockSize * kBlockSize;
          units = quiet / unit;
          aux += quiet;
          left -= quiet;
          first = (pairs * 4 - quiet) / 2;
        }
      }
      if (left) {
        Draw(parameters, first, sync, block, aux, &random_state, &strikes);
        aux += block;
        left -= block;
      }
    }
    while (strikes.left >= unit && !(strikes.any & ((1u << unit) - 1u))) {
      strikes.any >>= unit;
      for (auto& p : strikes.particle) p.frames >>= unit;
      strikes.left -= unit;
      ++units;
    }
    if (units) o = ring_.RenderFrames(o, units);
  } while (left | strikes.left);
  Random::Seed(random_state);

  diffuser_.Process(out, size);
  // Draw advances aux by at least one block. Only SkipQuietPairs can
  // fill the entire run with zeroes and leave the pointer here.
  return aux == start;
}

}  // namespace plaits
