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
  swarm_voice_ = allocator->Allocate<SwarmVoice>(kNumSwarmVoices);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  for (int i = 0; i < kNumSwarmVoices; ++i) {
    swarm_voice_[i].set_next(&swarm_voice_[(i + 1) % kNumSwarmVoices]);
    swarm_voice_[i].set_silence(NULL);
  }
  // The scratch buffers come first in the arena, see Render().
  silence_ = allocator->Allocate<float>(kBlockSize);
  for (size_t i = 0; i < kBlockSize; ++i) silence_[i] = 0.0f;
  block_.first = reinterpret_cast<char*>(swarm_voice_) + SwarmVoice::kBias;
  block_.limit = GrainEnvelope::kRatioUnit;
  block_.minus_half = -0.5f;
  block_.filter_step = 0.95f;
  block_.half = 0.5f;
  block_.frames = static_cast<float>(kBlockSize);
  block_.sine_offset = 2.5f * GrainEnvelope::kRatioUnit;
  block_.one = 1.0f;
  block_.scale = 1.0f / static_cast<float>(kNumSwarmVoices);
#endif
  held_frames_ = 0;
}

PLAITS_COLD_INIT_ATTR void SwarmEngine::Reset() {
  const float n = (kNumSwarmVoices - 1) / 2;
  for (int i = 0; i < kNumSwarmVoices; ++i) {
    float rank = (static_cast<float>(i) - n) / n;
    swarm_voice_[i].Init(rank);
  }
  // No parameter takes this value.
  note_ = timbre_ = morph_ = harmonics_ = 1.0e9f;
  block_.size = 0;
}

void SwarmEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  // Every call of whole blocks renders them one at a time.
  steady = true;
  const size_t block_size = parameters.in_blocks ? kBlockSize : size;
  const bool start_burst = parameters.trigger & TRIGGER_RISING_EDGE;
  const float harmonics = parameters.harmonics;
  bool reshaped = block_size != block_.size;
  // The pitch of a grain only depends on the note and on the spread.
  held_frames_ += size;
  bool settled = !start_burst && !reshaped && harmonics == harmonics_ &&
      held_frames_ < kMaxHeldFrames;
  block_.size = block_size;
  if (parameters.note != note_) {
    note_ = parameters.note;
    block_.f0 = NoteToFrequency(note_);
    settled = false;
  }
  if (parameters.timbre != timbre_) {
    timbre_ = parameters.timbre;
    density_ = NoteToFrequency(timbre_ * 120.0f) * 0.025f;
    reshaped = true;
  }
  if (parameters.morph != morph_) {
    morph_ = parameters.morph;
    size_ratio_ = (0.25f * GrainEnvelope::kRatioUnit) *
        SemitonesToRatio((1.0f - morph_) * 84.0f);
    // The last voice has 0.97^7 = 0.808 of this ratio. If its grains might
    // now overlap, evaluate every voice again.
    if (size_ratio_ < 1.25f * GrainEnvelope::kRatioUnit) settled = false;
    reshaped = true;
  }

  SwarmVoice* const first = swarm_voice_;
  SwarmVoice* const end = first + kNumSwarmVoices;
  SwarmVoice* voice;
  if (!settled) {
    harmonics_ = harmonics;
    block_.spread = harmonics * harmonics * harmonics;
    held_frames_ = 0;
    voice = first;
    do {
      voice->Unsettle(block_.spread);
    } while (++voice != end);
  }
  if (reshaped) {
    block_.density = density_ * static_cast<float>(block_size);
    float size_ratio = size_ratio_;
    voice = first;
    do {
      voice->set_shape(block_.density, size_ratio);
      size_ratio *= 0.97f;
    } while (++voice != end);
  }

  // Both outputs are accumulated even if the caller ignores one of them.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Voice supplies separate OUT and AUX buffers. The settled loop reads the
  // higher address, so a zero block above both buffers can seed the first
  // voice. Compare addresses as integers even for separate allocations.
  const uintptr_t silence = reinterpret_cast<uintptr_t>(silence_);
  const bool clears = block_size == kBlockSize &&
      reinterpret_cast<uintptr_t>(out + size) <= silence &&
      reinterpret_cast<uintptr_t>(aux + size) <= silence;
  first->set_silence(clears ? silence_ : NULL);
#else
  const bool clears = false;
#endif
  if (!clears) {
    for (size_t i = 0; i < size; ++i) out[i] = aux[i] = 0.0f;
  }

  block_.saw = out;
  block_.sine = aux;
  block_.end = out + size;
  block_.start_burst = start_burst;
  voice = first;
  for (;;) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (voice->settled() && SwarmVoice::RenderSettled(&voice, &block_)) break;
    if (clears && voice == first) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) {
        block_.saw[i] = block_.sine[i] = 0.0f;
      }
    }
    voice->Render(&block_);
#else
    if (!voice->RenderSettled(&block_)) voice->Render(&block_);
#endif
    if (++voice == end) {
      voice = first;
      block_.start_burst = false;
      block_.saw += block_size;
      block_.sine += block_size;
      if (block_.saw == block_.end) break;
    }
  }
}

}  // namespace plaits
