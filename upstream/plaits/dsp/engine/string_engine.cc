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
// Three voices of string synthesis.

#include "plaits/dsp/engine/string_engine.h"

#include <algorithm>

namespace plaits {

using namespace std;
using namespace stmlib;

// The official code delays pitch changes by 14 render calls. At the 44.1 kHz
// reference source rate use that count exactly; other experimental source
// rates preserve the 14-call delay as timed at 48 kHz.
#if PLAITS_INTERNAL_SAMPLE_RATE == 44100
static const size_t kF0DelaySamples = 14u;
#else
static const size_t kF0DelaySamples =
    (14u * kSampleRateHz + 24000u) / 48000u;
#endif

PLAITS_COLD_INIT_ATTR void StringEngine::Init(BufferAllocator* allocator) {
  temp_buffer_ = allocator->Allocate<float>(kMaxBlockSize);
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].Init(allocator);
    f0_[i] = 0.01f;
  }
  active_string_ = kNumStrings - 1;
  f0_delay_.Init(allocator->Allocate<float>(16));
}

PLAITS_COLD_INIT_ATTR void StringEngine::Reset() {
  f0_delay_.Reset();
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].Reset();
  }
}

void StringEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  int triggered = -1;
  if (parameters.trigger & TRIGGER_RISING_EDGE) {
    // 8 in original firmware version.
    // 05.01.18: mic.w: problem with microbrute.
    f0_[active_string_] = f0_delay_.ReadInteger(kF0DelaySamples);
    if (++active_string_ == kNumStrings) active_string_ = 0;
    triggered = active_string_;
  }
  
  const float f0 = NoteToFrequency(parameters.note);
  f0_[active_string_] = f0;
  f0_delay_.Write(f0);

  // ExciteLowPass only declares a fixed point after the noise burst.
  // The summed auxiliary sample then stays constant until a trigger,
  // even while pitch, damping or dispersion move. Keep the original
  // voice order, including the silent filter's skipped addition.
  static_assert(kNumStrings == 3, "check all voices before reusing excitation");
  // Overlapping outputs require the original interleaved additions.
  const uintptr_t main_addr = reinterpret_cast<uintptr_t>(out);
  const uintptr_t aux_addr = reinterpret_cast<uintptr_t>(aux);
  const uintptr_t gap = main_addr < aux_addr ?
      aux_addr - main_addr : main_addr - aux_addr;
  const bool held = triggered < 0 && size <= kMaxBlockSize &&
      gap >= size * sizeof(float) &&
      voice_[0].excitation_held() && voice_[1].excitation_held() &&
      voice_[2].excitation_held();
  float excitation = 0.0f;
  if (held) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    for (int i = 0; i < kNumStrings; ++i) {
      const float sample = voice_[i].excitation_sample();
      if (sample != 0.0f) excitation += sample;
    }
  }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
  for (size_t i = 0; i < size; ++i) {
    out[i] = 0.0f;
    aux[i] = excitation;
  }
  
  const StringVoice::Controls controls(
      parameters.accent, parameters.harmonics,
      parameters.timbre * parameters.timbre, parameters.morph);
  const String::Parameters shared(
      controls.non_linearity, controls.brightness, controls.damping);
  if (held) {
    for (int i = 0; i < kNumStrings; ++i) {
      voice_[i].RenderHeld(f0_[i], shared, out, size);
    }
    return;
  }
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].RenderPrepared(
        i == triggered,
        f0_[i],
        shared,
        temp_buffer_,
        out,
        aux,
        size);
  }
}

}  // namespace plaits
