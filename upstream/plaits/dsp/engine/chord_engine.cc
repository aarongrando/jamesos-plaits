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
// Chords: wavetable and divide-down organ/string machine.

#include "plaits/dsp/engine/chord_engine.h"

#include <algorithm>

#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void ChordEngine::Init(BufferAllocator* allocator) {
  for (int i = 0; i < kChordNumVoices; ++i) {
    divide_down_voice_[i].Init();
    wavetable_voice_[i].Init();
  }
  chords_.Init(allocator);
  settled_ = false;
  
  morph_lp_ = 0.0f;
  timbre_lp_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void ChordEngine::Reset() {
  chords_.Reset();
  settled_ = false;
}

const float fade_point[kChordNumVoices] = {
  0.55f, 0.47f, 0.49f, 0.51f, 0.53f
};

const int kRegistrationTableSize = 8;
const float registrations[kRegistrationTableSize][kChordNumHarmonics * 2] = {
  { 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f },  // Square
  { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },  // Saw
  { 0.5f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f },  // Saw + saw
  { 0.33f, 0.0f, 0.33f, 0.0f, 0.33f, 0.0f },  // Full saw
  { 0.33f, 0.0f, 0.0f, 0.33f, 0.0f, 0.33f },  // Full saw + square hybrid
  { 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f },  // Saw + high square harmo
  { 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.5f },  // Square + high square harmo
  { 0.0f, 0.1f, 0.1f, 0.0f, 0.2f, 0.6f },  // // Saw+square + high harmo
};

#define WAVE(bank, row, column) &wav_integrated_waves[(bank * 64 + row * 8 + column) * 132]

const int16_t* const wavetable[] = {
  WAVE(2, 6, 1),
  WAVE(2, 6, 6),
  WAVE(2, 6, 4),
  WAVE(0, 6, 0),
  WAVE(0, 6, 1),
  WAVE(0, 6, 2),
  WAVE(0, 6, 7),
  WAVE(2, 4, 7),
  WAVE(2, 4, 6),
  WAVE(2, 4, 5),
  WAVE(2, 4, 4),
  WAVE(2, 4, 3),
  WAVE(2, 4, 2),
  WAVE(2, 4, 1),
  WAVE(2, 4, 0),
};

void ChordEngine::Render(
    const EngineParameters& parameters,
    float* __restrict out,
    float* __restrict aux,
    size_t size,
    bool* already_enveloped) {
  ONE_POLE(morph_lp_, parameters.morph, 0.1f);
  ONE_POLE(timbre_lp_, parameters.timbre, 0.1f);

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

  // Check the filtered controls and the quantized chord each block.
  // A hit reuses only the settled ramps. New targets take the ordinary path.
  steady = false;
  if (__builtin_expect(settled_ &&
      settled_note_ == parameters.note && settled_morph_ == morph_lp_ &&
      settled_chord_ == chords_.chord_index() &&
      settled_timbre_ == timbre_lp_, 0)) {
    steady = true;
    if (settled_divide_) {
      StringSynthOscillator::RenderVoices(
          divide_down_voice_, settled_divide_, settled_aux_,
          NULL, NULL, NULL, out, aux, size);
    }
    for (int note = 0; note < kChordNumVoices; ++note) {
      const int bit = 1 << note;
      if (bit & settled_wave_) {
        wavetable_voice_[note].RenderSettled(
            wavetable, bit & settled_aux_ ? aux : out, size);
      }
    }
  } else {
    bool settled = true;
    int wave_mask = 0;
    int divide_mask = 0;
    StringSynthOscillator::Drawbars drawbars;

    // Outside the five staggered crossfades all notes use one oscillator
    // family. Leave a rounding margin beyond the last fade (0.55 + 0.02).
    const bool wavetable_only = morph_lp_ >= 0.571f;
    if (!wavetable_only) {
      const float registration = FiniteMax(1.0f - morph_lp_ * 2.15f, 0.0f);
      drawbars.Interpolate(
          registration * (kRegistrationTableSize - 1.001f), registrations);
    }

    // Start with ratios and note amplitudes, then scale them in place.
    float frequency[kChordNumVoices];
    float wavetable_gain[kChordNumVoices];
    const int aux_note_mask = chords_.ComputeChordInversion(
        timbre_lp_, frequency, wavetable_gain);

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep the target's pitch rounding. Apply the detune to the whole
    // semitone before multiplying by the fractional pitch and chord ratio.
    float f0;
    {
#pragma clang fp reassociate(off)
      const float note = FiniteClamp(parameters.note - 9.0f, -128.0f, 127.0f);
      const int cell = static_cast<int>((note + 128.0f) * 256.0f);
      f0 = (a0 * 0.25f * 0.998f) * lut_pitch_ratio_high[cell >> 8] *
          lut_pitch_ratio_low[cell & 255];
    }
#else
    const float f0 = NoteToFrequency(parameters.note) * 0.998f;
#endif
    const float waveform = FiniteMax((morph_lp_ - 0.535f) * 2.15f, 0.0f);

    const auto note_pitch = [&](int note) __attribute__((always_inline)) {
      float note_f0 = f0 * frequency[note];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Round the note pitch before applying the wavetable detune.
      __asm__("" : "+r"(note_f0));
#endif
      return note_f0;
    };
    const auto render_wave = [&](int note, float note_f0)
        __attribute__((always_inline)) {
      settled &= wavetable_voice_[note].RenderChord(
          note_f0 * 1.004f, wavetable_gain[note], waveform, wavetable,
          (1 << note) & aux_note_mask ? aux : out, size);
    };

    if (wavetable_only) {
      // No string mix needs the pitches. Apply the wavetable detune
      // directly, with the same rounding as the original wave-only path.
      wave_mask = (1 << kChordNumVoices) - 1;
      for (int note = 0; note < kChordNumVoices; ++note) {
        render_wave(note, note_pitch(note));
      }
    } else {
      float divide_down_gain[kChordNumVoices];
      for (int note = 0; note < kChordNumVoices; ++note) {
        const float note_f0 = note_pitch(note);
        frequency[note] = note_f0;
        const float wavetable_amount = FiniteClamp(
            50.0f * (morph_lp_ - fade_point[note]), 0.0f, 1.0f);
        const float divide_down_amount = (1.0f - wavetable_amount) *
            FiniteClamp(4.0f - note_f0 * 32.0f, 0.0f, 1.0f);
        if (wavetable_amount) wave_mask |= 1 << note;
        if (divide_down_amount) divide_mask |= 1 << note;
        const float amplitude = wavetable_gain[note];
        wavetable_gain[note] = amplitude * wavetable_amount;
        divide_down_gain[note] = amplitude * divide_down_amount;
      }
      // The string voices need silent outputs, so they come first.
      if (divide_mask) {
        settled = StringSynthOscillator::RenderVoices(
            divide_down_voice_, divide_mask, aux_note_mask,
            frequency, divide_down_gain, &drawbars, out, aux, size);
      }
      for (int note = 0; note < kChordNumVoices; ++note) {
        if (wave_mask & (1 << note)) render_wave(note, frequency[note]);
      }
    }
    settled_ = settled;
    if (settled) {
      settled_note_ = parameters.note;
      settled_morph_ = morph_lp_;
      settled_chord_ = chords_.chord_index();
      settled_timbre_ = timbre_lp_;
      settled_aux_ = aux_note_mask;
      settled_wave_ = wave_mask;
      settled_divide_ = divide_mask;
    }
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  if (size == kBlockSize) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < kBlockSize; ++i) {
      out[i] += aux[i];
      aux[i] *= 3.0f;
    }
    return;
  }
#endif
  for (size_t i = 0; i < size; ++i) {
    out[i] += aux[i];
    aux[i] *= 3.0f;
  }
}

}  // namespace plaits
