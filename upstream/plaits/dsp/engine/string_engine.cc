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

#include "stmlib/utils/random.h"

#include "plaits/dsp/noise/random_blocks.h"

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
  lines_ = allocator->Allocate<float>(
      kNumStrings * String::kLineSize + kStringRunSize);
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].Init(line(i));
    f0_[i] = 0.01f;
  }
  active_string_ = kNumStrings - 1;
  cached_ = false;
  f0_delay_.Init(allocator->Allocate<float>(kF0DelaySize));
}

PLAITS_COLD_INIT_ATTR void StringEngine::Reset() {
  f0_delay_.Reset();
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].Reset(line(i));
  }
}

PLAITS_COLD_INIT_ATTR void StringEngine::SaveState(SavedState* dest) const {
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].SaveState(&dest->voice[i]);
    dest->f0[i] = f0_[i];
  }
  dest->active_string = active_string_;
}

PLAITS_COLD_INIT_ATTR void StringEngine::RestoreState(const SavedState& src) {
  for (int i = 0; i < kNumStrings; ++i) {
    voice_[i].RestoreState(src.voice[i]);
    f0_[i] = src.f0[i];
  }
  active_string_ = src.active_string;
  cached_ = false;
}

void StringEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  // Direct requests already end at run boundaries. Standalone engine
  // callers can supply a longer run, with a trigger on its first block.
  if (__builtin_expect(size <= kStringRunSize, 1)) {
    RenderRun(parameters, out, aux, size);
    return;
  }
  EngineParameters held = parameters;
  while (size > kStringRunSize) {
    RenderRun(held, out, aux, kStringRunSize);
    held.trigger &= ~TRIGGER_RISING_EDGE;
    out += kStringRunSize;
    aux += kStringRunSize;
    size -= kStringRunSize;
  }
  RenderRun(held, out, aux, size);
}

void StringEngine::RenderRun(
    const EngineParameters& parameters, float* out, float* aux, size_t size) {
  int triggered = -1;
  if (parameters.trigger & TRIGGER_RISING_EDGE) {
    // 8 in original firmware version.
    // 05.01.18: mic.w: problem with microbrute.
    f0_[active_string_] = f0_delay_.ReadInteger(kF0DelaySamples);
    voice_[active_string_].Refresh();
    if (++active_string_ == kNumStrings) active_string_ = 0;
    triggered = active_string_;
  }
  
  // A trigger rotates the active string even when the note is unchanged.
  // The pitch history still advances once for each original block.
  if (__builtin_expect(!cached_ || triggered >= 0 ||
                       last_note_ != parameters.note, 0)) {
    last_note_ = parameters.note;
    f0_[active_string_] = NoteToFrequency(parameters.note);
    voice_[active_string_].Refresh();
  }
  const float f0 = f0_[active_string_];
  for (size_t i = 0; i < size; i += kBlockSize) f0_delay_.Write(f0);

  // After its noise burst, each excitation filter can settle to a
  // constant. Sum the leading settled voices once. Stop at the first
  // changing voice so later additions keep their original rounding
  // order, including the silent filter's skipped addition.
  // Overlapping outputs require the original interleaved additions.
  const uintptr_t main_addr = reinterpret_cast<uintptr_t>(out);
  const uintptr_t aux_addr = reinterpret_cast<uintptr_t>(aux);
  const uintptr_t gap = main_addr < aux_addr ?
      aux_addr - main_addr : main_addr - aux_addr;
  float excitation = 0.0f;
  int held_count = 0;
  if (triggered < 0 && gap >= size * sizeof(float)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    while (held_count < kNumStrings && voice_[held_count].excitation_held()) {
      const float value = voice_[held_count].excitation_sample();
      if (value != 0.0f) excitation += value;
      ++held_count;
    }
  }
  
  if (size == kBlockSize) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
    for (size_t i = 0; i < kBlockSize; ++i) {
      out[i] = 0.0f;
      aux[i] = excitation;
    }
  } else {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
    for (size_t i = 0; i < size; ++i) {
      out[i] = 0.0f;
      aux[i] = excitation;
    }
  }

  // Reuse only the coefficients. Delay interpolation and excitation
  // still run on every call with their original block boundaries.
  if (__builtin_expect(!cached_ || last_accent_ != parameters.accent ||
      last_harmonics_ != parameters.harmonics ||
      last_timbre_ != parameters.timbre || last_morph_ != parameters.morph, 0)) {
    cached_ = true;
    last_accent_ = parameters.accent;
    last_harmonics_ = parameters.harmonics;
    last_timbre_ = parameters.timbre;
    last_morph_ = parameters.morph;
    const StringVoice::Controls controls(
        parameters.accent, parameters.harmonics,
        parameters.timbre * parameters.timbre, parameters.morph);
    shared_.Update(controls.non_linearity, controls.brightness, controls.damping);
    for (int i = 0; i < kNumStrings; ++i) voice_[i].Refresh();
  }
  if (__builtin_expect(size % kBlockSize, 0)) {
    for (int i = 0; i < kNumStrings; ++i) voice_[i].Refresh();
  }
  // Strings that hear their noise take turns drawing it in blocks of 12.
  const bool dispersion = shared_.non_linearity > 0.0f;
  float* const temp = line(kNumStrings);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
  for (int i = 0; i < kNumStrings; ++i) {
    // Settled voices come first, and their excitations are already in aux.
    const bool held = i < held_count || voice_[i].Excite(
        i == triggered, f0_[i], shared_.brightness, temp, aux, size);
    voice_[i].Render(f0_[i], shared_, held, line(i), temp, out, size);
  }
  // All strings must be at full rate and past their excitation bursts.
  static_assert(kNumStrings == 3, "test every rotating string");
  const float lowest = FiniteMin(FiniteMin(f0_[0], f0_[1]), f0_[2]);
  const uint32_t noise_left = voice_[0].noise_samples_left() |
      voice_[1].noise_samples_left() | voice_[2].noise_samples_left();
  steady = !noise_left && String::FullRate(lowest) &&
      (!dispersion || shared_.noise_amount == 0.0f);
  if (dispersion && size > kBlockSize) {
    static_assert(kNumStrings == 3, "each string draws every third block");
    uint32_t rng = Random::state();
    for (size_t i = kBlockSize; i < size; i += kBlockSize) {
      rng = SkipThreeRandomBlocks(rng);
    }
    Random::Seed(rng);
  }
}

}  // namespace plaits
