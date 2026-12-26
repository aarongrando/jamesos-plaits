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
  settled_ = false;
  morph_lp_ = 0.0f;
  svf_[0].Init();
  svf_[1].Init();
  ensemble_.Init(allocator->Allocate<Ensemble::E::T>(1024));
}

PLAITS_COLD_INIT_ATTR void StringMachineEngine::Reset() {
  chords_.Reset();
  settled_ = false;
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

  {
    float* l = out;
    float* r = aux;
    size_t n = size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    for (; n >= kBlockSize; n -= kBlockSize) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) *l++ = *r++ = 0.0f;
    }
#endif
    for (; n; --n) *l++ = *r++ = 0.0f;
  }
  const float f0 = NoteToFrequency(parameters.note) * 0.998f;

  // Alternate the four notes between the two filter inputs.
  constexpr int voices = (1 << kChordNumNotes) - 1;
  constexpr int odd_notes = (1 << 1) | (1 << 3);

  // Check the filtered controls and the quantized chord each block.
  steady = false;
  if (__builtin_expect(settled_ &&
      settled_note_ == parameters.note && settled_morph_ == morph_lp_ &&
      settled_chord_ == chords_.chord_index(), 0)) {
    steady = true;
    StringSynthOscillator::RenderVoices(
        divide_down_voice_, voices, odd_notes, NULL, NULL, NULL,
        out, aux, size);
  } else {
    StringSynthOscillator::Drawbars drawbars;
    const float registration = FiniteMax(morph_lp_, 0.0f);
    drawbars.Interpolate(
        registration * (kRegistrationTableSize - 1.001f), registrations);

    // Folding the quarter gain into the pitch fade keeps every term
    // scaled by an exact power of two.
    const float* ratios = chords_.ratios();
    float frequency[kChordNumNotes];
    float gain[kChordNumNotes];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
    for (int note = 0; note < kChordNumNotes; ++note) {
      const float note_f0 = f0 * ratios[note];
      frequency[note] = note_f0;
      gain[note] = FiniteClamp(1.0f - note_f0 * 8.0f, 0.0f, 0.25f);
    }
    const bool settled = StringSynthOscillator::RenderVoices(
        divide_down_voice_, voices, odd_notes, frequency, gain, &drawbars,
        out, aux, size);

    settled_ = settled;
    if (settled) {
      settled_note_ = parameters.note;
      settled_morph_ = morph_lp_;
      settled_chord_ = chords_.chord_index();
    }
  }

  // Pass through VCF. With a resonance of 1, holding the band-pass state
  // multiplied by f leaves five operations per filter.
  //   lp += f * bp, bp += f * (in - bp - lp)
  const float cutoff = 2.2f * f0 * SemitonesToRatio(120.0f * parameters.timbre);
  svf_[0].set_f(cutoff);
  svf_[1].set_f(cutoff * 1.5f);

  // Mixdown.
  {
    const float f0_ = svf_[0].f_, f1_ = svf_[1].f_;
    const float square_0 = f0_ * f0_, square_1 = f1_ * f1_;
    const float decay_0 = 1.0f - f0_, decay_1 = 1.0f - f1_;
    float lp0 = svf_[0].lp_, bp0 = svf_[0].bp_ * f0_;
    float lp1 = svf_[1].lp_, bp1 = svf_[1].bp_ * f1_;
    // Write the dry mix into the ensemble delay as each pair is filtered.
    const float amount = __builtin_fabsf(parameters.timbre - 0.5f) * 2.0f;
    const float depth = 0.35f + 0.65f * parameters.timbre;
    ensemble_.set_amount(amount);
    ensemble_.set_depth(depth);
    auto mix = [&](const float* __restrict out, const float* __restrict aux,
                   float* __restrict dest, size_t size) {
      float* other = dest + Ensemble::kChannel;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(2)
#endif
      for (; size; --size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Advance each pointer on its own, in the low registers. The
        // accesses then share packets with the arithmetic.
        __asm__("" : "+w"(out), "+w"(aux), "+w"(dest), "+w"(other));
#endif
        lp0 += bp0;
        bp0 = bp0 * decay_0 + (*out++ - lp0) * square_0;
        lp1 += bp1;
        bp1 = bp1 * decay_1 + (*aux++ - lp1) * square_1;
        // 0.66 lp0 + 0.33 lp1 and 0.66 lp1 + 0.33 lp0, over the input gain.
        const float sum = lp0 + lp1;
        *dest++ = lp0 + sum;
        *other++ = lp1 + sum;
      }
    };
    ensemble_.ProcessWithInput(
        out, aux, size, !(parameters.skip & ENGINE_SKIP_AUX), mix);
    svf_[0].lp_ = lp0; svf_[0].bp_ = bp0 / f0_;
    svf_[1].lp_ = lp1; svf_[1].bp_ = bp1 / f1_;
  }
}

}  // namespace plaits
