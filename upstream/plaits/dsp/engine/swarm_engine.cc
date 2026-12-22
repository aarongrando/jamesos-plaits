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
  previous_f0_ = 0.0f;
  previous_spread_ = 0.0f;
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
  float f0 = NoteToFrequency(parameters.note);
  const float control_rate = static_cast<float>(size);
  float density = NoteToFrequency(parameters.timbre * 120.0f) * \
      0.025f * control_rate;
  const float spread = parameters.harmonics * parameters.harmonics * \
      parameters.harmonics;
  float size_ratio = 0.25f * SemitonesToRatio(
      (1.0f - parameters.morph) * 84.0f);
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Inlining the voice must not regroup these two pitch-table products
  // with the oscillator detuning and grain envelope increments.
  __asm__("" : "+r"(f0), "+r"(density));
#endif

  const bool start_burst = parameters.trigger & TRIGGER_RISING_EDGE;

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
  
  const bool same_controls = f0 == previous_f0_ && spread == previous_spread_;
  previous_f0_ = f0;
  previous_spread_ = spread;
  SwarmVoice* voice = swarm_voice_;
  SwarmCurve curve = { 0.0f, 0.0f, 0.0f, 0.0f };
  for (int i = 0; i < kNumSwarmVoices; ++i) {
    voice[i].Render(
        f0,
        density,
        start_burst,
        same_controls,
        spread,
        size_ratio,
        out,
        aux,
        size,
        &curve);
    size_ratio *= 0.97f;
  }
  // Only blocks of kBlockSize frames contribute to the curve.
  if (size == kBlockSize) {
    out[0] += curve.first;
    float value = curve.value;
    float slope = curve.slope;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t i = 1; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      out[i] += value;
      value += slope;
      slope += curve.bend;
    }
  }
}

}  // namespace plaits
