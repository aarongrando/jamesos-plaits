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
  // No parameter takes this value.
  note_ = timbre_ = morph_ = harmonics_ = 1.0e9f;
  size_ = 0;
}

PLAITS_COLD_INIT_ATTR void SwarmEngine::Reset() {
  const float n = (kNumSwarmVoices - 1) / 2;
  for (int i = 0; i < kNumSwarmVoices; ++i) {
    float rank = (static_cast<float>(i) - n) / n;
    swarm_voice_[i].Init(rank);
  }
}

// Add a cubic by its differences.
template<bool cubic>
static inline __attribute__((always_inline)) void AddCurve(
    const float* curve, float bend, float* out) {
  float value = curve[0];
  float slope = curve[1] + curve[2];
  float second = curve[2] * 2.0f;
  if (cubic) {
    slope += curve[3];
    second += bend;
  }
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
  for (size_t i = 0; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    out[i] += value;
    value += slope;
    slope += second;
    if (cubic) second += bend;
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
  if (parameters.timbre != timbre_ || size != size_) {
    timbre_ = parameters.timbre;
    size_ = size;
    density_ = NoteToFrequency(timbre_ * 120.0f) * 0.025f *
        static_cast<float>(size);
  }
  if (parameters.morph != morph_) {
    morph_ = parameters.morph;
    size_ratio_ = 0.25f * SemitonesToRatio((1.0f - morph_) * 84.0f);
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // For twelve frames, clear only the mixes that will be rendered.
  if (size == 12) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < 12; ++i) out[i] = 0.0f;
    if (parameters.skip & ENGINE_SKIP_AUX) {
      aux = nullptr;
    } else {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < 12; ++i) aux[i] = 0.0f;
    }
  } else
#endif
  {
    fill(&out[0], &out[size], 0.0f);
    if (parameters.skip & ENGINE_SKIP_AUX) {
      aux = nullptr;
    } else {
      fill(&aux[0], &aux[size], 0.0f);
    }
  }
  
  SwarmBlock block = {
      f0_, density_, harmonics * harmonics * harmonics, start_burst,
      out, aux, size, { 0.0f, 0.0f, 0.0f, 0.0f } };
  SwarmVoice* voice = swarm_voice_;
  SwarmVoice* const end = voice + kNumSwarmVoices;
  float size_ratio = size_ratio_;
  do {
    if (!settled || !voice->RenderSettled(size_ratio, &block)) {
      voice->Render(size_ratio, &block);
    }
    size_ratio *= 0.97f;
  } while (++voice != end);
  // Only blocks of kBlockSize frames contribute to the curve.
  if (size == kBlockSize) {
    const float bend = block.curve[3] * 6.0f;
    if (bend != 0.0f) {
      AddCurve<true>(block.curve, bend, out);
    } else {
      AddCurve<false>(block.curve, bend, out);
    }
  }
}

}  // namespace plaits
