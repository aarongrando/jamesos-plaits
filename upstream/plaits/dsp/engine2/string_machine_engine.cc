// Copyright 2021 Emilie Gillet.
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
// String machine emulation with filter and chorus.

#include "plaits/dsp/engine2/string_machine_engine.h"

#include <algorithm>

#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void StringMachineEngine::Init(BufferAllocator* allocator) {
  for (int i = 0; i < kChordNumNotes; ++i) {
    divide_down_voice_[i].Init();
  }
  chords_.Init(allocator);
  settled_size_ = 0;
  morph_lp_ = 0.0f;
  svf_[0].Init();
  svf_[1].Init();
  ensemble_.Init(allocator->Allocate<Ensemble::E::T>(1024));
}

PLAITS_COLD_INIT_ATTR void StringMachineEngine::Reset() {
  chords_.Reset();
  settled_size_ = 0;
  ensemble_.Reset();
}

const int kRegistrationTableSize = 11;
const float registrations[kRegistrationTableSize][kChordNumHarmonics * 2] = {
  { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },    // Saw
  { 0.5f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f },    // Saw + saw
  { 0.4f, 0.0f, 0.2f, 0.0f, 0.4f, 0.0f },    // Full saw
  { 0.3f, 0.0f, 0.0f, 0.3f, 0.0f, 0.4f },    // Full saw + square hybrid
  { 0.3f, 0.0f, 0.0f, 0.0f, 0.0f, 0.7f },    // Saw + high square harmo
  { 0.2f, 0.0f, 0.0f, 0.2f, 0.0f, 0.6f },    // Weird hybrid
  { 0.0f, 0.2f, 0.1f, 0.0f, 0.2f, 0.5f },    // Sawsquare high harmo
  { 0.0f, 0.3f, 0.0f, 0.3f, 0.0f, 0.4f },    // Square high armo
  { 0.0f, 0.4f, 0.0f, 0.3f, 0.0f, 0.3f },    // Full square
  { 0.0f, 0.5f, 0.0f, 0.5f, 0.0f, 0.0f },    // Square + Square
  { 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f },    // Square
};

void StringMachineEngine::Render(
    const EngineParameters& parameters,
    float* __restrict out,
    float* __restrict aux,
    size_t size,
    bool* already_enveloped) {
  ONE_POLE(morph_lp_, parameters.morph, 0.1f);

  chords_.set_chord(parameters.harmonics);

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  if (size == kBlockSize) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < kBlockSize; ++i) out[i] = aux[i] = 0.0f;
  } else
#endif
  {
    for (size_t i = 0; i < size; ++i) out[i] = aux[i] = 0.0f;
  }
  const float f0 = NoteToFrequency(parameters.note) * 0.998f;

  // Check the filtered controls and the quantized chord each block.
  // A hit reuses only the settled ramps. All voices still render in
  // order and any new target or block length takes the ordinary path.
  if (__builtin_expect(settled_size_ == size && size != 0 &&
      settled_note_ == parameters.note && settled_morph_ == morph_lp_ &&
      settled_chord_ == chords_.chord_index(), 0)) {
    for (int note = 0; note < kChordNumNotes; ++note) {
      divide_down_voice_[note].RenderSettled(note & 1 ? aux : out, size);
    }
  } else {
    bool settled = true;
    StringSynthOscillator::Drawbars drawbars;
    const float registration = FiniteMax(morph_lp_, 0.0f);
    drawbars.Interpolate(
        registration * (kRegistrationTableSize - 1.001f), registrations);

    // Folding the quarter gain into the pitch fade keeps every term
    // scaled by an exact power of two.
    const float* ratios = chords_.ratios();
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(2)
#endif
    for (int note = 0; note < kChordNumNotes; ++note) {
      const float note_f0 = f0 * ratios[note];
      float divide_down_gain = 1.0f - note_f0 * 8.0f;
      divide_down_gain = FiniteClamp(divide_down_gain, 0.0f, 0.25f);
      settled &= divide_down_voice_[note].RenderPrepared(
          note_f0,
          &drawbars,
          divide_down_gain,
          note & 1 ? aux : out,
          size);
    }

    if (settled) {
      settled_size_ = size;
      settled_note_ = parameters.note;
      settled_morph_ = morph_lp_;
      settled_chord_ = chords_.chord_index();
    } else {
      settled_size_ = 0;
    }
  }

  // Pass through VCF.
  const float cutoff = 2.2f * f0 * SemitonesToRatio(120.0f * parameters.timbre);
  svf_[0].set_f_q(cutoff, 1.0f);
  svf_[1].set_f_q(cutoff * 1.5f, 1.0f);

  // Mixdown.
  {
    const float f0_ = svf_[0].f_, d0 = svf_[0].damp_;
    const float f1_ = svf_[1].f_, d1 = svf_[1].damp_;
    float lp0 = svf_[0].lp_, bp0 = svf_[0].bp_;
    float lp1 = svf_[1].lp_, bp1 = svf_[1].bp_;
    // Write the dry mix into the ensemble delay as each pair is filtered.
    const float amount = __builtin_fabsf(parameters.timbre - 0.5f) * 2.0f;
    const float depth = 0.35f + 0.65f * parameters.timbre;
    ensemble_.set_amount(amount);
    ensemble_.set_depth(depth);
    auto mix = [&](float* __restrict out, float* __restrict aux,
                   float* __restrict dest, size_t size) {
      for (size_t i = 0; i < size; ++i) {
        const float in0 = out[i];
        const float in1 = aux[i];
        float bp_normalized = bp0 * d0;
        float notch = in0 - bp_normalized;
        lp0 += f0_ * bp0;
        float hp = notch - lp0;
        bp0 += f0_ * hp;
        bp_normalized = bp1 * d1;
        notch = in1 - bp_normalized;
        lp1 += f1_ * bp1;
        hp = notch - lp1;
        bp1 += f1_ * hp;
        *dest++ = out[i] = 0.66f * lp0 + 0.33f * lp1;
        *dest++ = aux[i] = 0.66f * lp1 + 0.33f * lp0;
      }
    };
    ensemble_.ProcessWithInput(
        out, aux, size, !(parameters.skip & ENGINE_SKIP_AUX), mix);
    svf_[0].lp_ = lp0; svf_[0].bp_ = bp0;
    svf_[1].lp_ = lp1; svf_[1].bp_ = bp1;
  }
}

}  // namespace plaits
