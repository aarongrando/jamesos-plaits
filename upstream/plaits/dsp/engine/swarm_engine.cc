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
// Swarm of sawtooths and sines.

#include "plaits/dsp/engine/swarm_engine.h"

#include <algorithm>

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void SwarmEngine::Init(BufferAllocator* allocator) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // RenderSettled fetches the next voice's envelope while finishing the
  // current saw, including on the last iteration. Reserve that lookahead
  // inside the voice arena. It never contributes to either output.
  swarm_voice_ = allocator->Allocate<SwarmVoice>(kNumSwarmVoices + 1);
  swarm_voice_[kNumSwarmVoices].Init(0.0f);
#else
  swarm_voice_ = allocator->Allocate<SwarmVoice>(kNumSwarmVoices);
#endif
  // No parameter takes this value.
  note_ = timbre_ = morph_ = harmonics_ = 1.0e9f;
}

PLAITS_COLD_INIT_ATTR void SwarmEngine::Reset() {
  const float n = (kNumSwarmVoices - 1) / 2;
  for (int i = 0; i < kNumSwarmVoices; ++i) {
    float rank = (static_cast<float>(i) - n) / n;
    swarm_voice_[i].Init(rank);
  }
}

void SwarmEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const bool start_burst = parameters.trigger & TRIGGER_RISING_EDGE;
  const float harmonics = parameters.harmonics;
  // The pitch of a grain only depends on the note and on the spread.
  bool settled = !start_burst && size == kBlockSize && harmonics == harmonics_;
  harmonics_ = harmonics;
  if (parameters.note != note_) {
    note_ = parameters.note;
    f0_ = NoteToFrequency(note_);
    settled = false;
  }
  if (parameters.timbre != timbre_) {
    timbre_ = parameters.timbre;
    density_ = NoteToFrequency(timbre_ * 120.0f) * 0.025f;
  }
  if (parameters.morph != morph_) {
    morph_ = parameters.morph;
    size_ratio_ = (0.25f * GrainEnvelope::kRatioUnit) *
        SemitonesToRatio((1.0f - morph_) * 84.0f);
    // The last voice has 0.97^7 = 0.808 of this ratio. If its grains might
    // now overlap, evaluate every voice again.
    if (size_ratio_ < 1.25f * GrainEnvelope::kRatioUnit) settled = false;
  }

  // Both outputs are accumulated even if the caller ignores one of them.
  if (__builtin_expect(size == kBlockSize, 1)) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t i = 0; i < kBlockSize; ++i) out[i] = aux[i] = 0.0f;
  } else {
    for (size_t i = 0; i < size; ++i) out[i] = aux[i] = 0.0f;
  }

  SwarmVoice* voice = swarm_voice_;
  SwarmVoice* const end = voice + kNumSwarmVoices;
  SwarmBlock block;
  block.density = density_ * static_cast<float>(size);
  block.saw = out;
  block.sine = aux;
  block.f0 = f0_;
  block.spread = harmonics * harmonics * harmonics;
  block.start_burst = start_burst;
  block.size = size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  block.size_ratio = size_ratio_;
  if (settled) {
    block.end = reinterpret_cast<char*>(end) + SwarmVoice::kBias;
    block.limit = GrainEnvelope::kRatioUnit;
    block.minus_half = -0.5f;
    block.filter_step = 0.95f;
    block.half = 0.5f;
    block.frames = static_cast<float>(kBlockSize);
    block.low_norm = 0x3f000001;  // The first float above 0.5.
    block.norm_range = 0x40000000 - 0x3f000001;
    block.sine_offset = 2.5f * GrainEnvelope::kRatioUnit;
    block.one = 1.0f;
    block.ratio_step = 0.97f;
  }
  do {
    if (settled && voice->settled()) {
      bool wrapped;
      voice = SwarmVoice::RenderSettled(voice, &block, &wrapped);
      if (voice == end) break;
      if (wrapped) {
        voice->FinishSettled(&block);
        continue;
      }
    }
    voice->Render(block.size_ratio, &block);
    block.size_ratio *= 0.97f;
  } while (++voice != end);
#else
  // No ratio reaches infinity, so a block that is not settled moves every voice.
  const float limit = settled ? GrainEnvelope::kRatioUnit : __builtin_inff();
  float size_ratio = size_ratio_;
  do {
    if (!voice->RenderSettled(size_ratio, limit, &block)) {
      voice->Render(size_ratio, &block);
    }
    size_ratio *= 0.97f;
  } while (++voice != end);
#endif
}

}  // namespace plaits
