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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  cache_ = allocator->Allocate<ChordWavetableVoice::Cache>(2);
  if (cache_) cache_[0].index = cache_[1].index = -1;
#else
  cache_ = nullptr;
#endif
  settled_ = false;
  
  morph_lp_ = 0.0f;
  timbre_lp_ = 0.0f;
  // No note compares equal to this one.
  note_ = __builtin_nanf("");
}

PLAITS_COLD_INIT_ATTR void ChordEngine::Reset() {
  chords_.Reset();
  // The scratch area is shared with every other engine.
  if (cache_) cache_[0].index = cache_[1].index = -1;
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

// Neighboring notes share one call so we save the registers just once.
// Returning here releases the wave scratch space before the strings run.
// The gains follow the pitch ratios in the same array.
__attribute__((noinline)) bool ChordEngine::RenderWaves(
    const float* notes,
    int first,
    int last,
    int aux_note_mask,
    float* out,
    float* aux,
    size_t size) {
  ChordWavetableVoice::Waves waves;
  waves.Init(f0_, FiniteMax((morph_lp_ - 0.535f) * 2.15f, 0.0f), size,
             cache_, out, aux);
  waves.voice = &wavetable_voice_[first];
  waves.ratio = notes + first;
  waves.gain = notes + first + kChordNumVoices;
  return ChordWavetableVoice::RenderChord(
      &waves, last - first, aux_note_mask >> first, wavetable);
}

PLAITS_COMPACT void ChordEngine::Render(
    const EngineParameters& parameters,
    float* __restrict out,
    float* __restrict aux,
    size_t size,
    bool* already_enveloped) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  // A new chord or note, or a control still on its way, moves the ramps again.
  const float previous_morph = morph_lp_;
  const float previous_timbre = timbre_lp_;
  const int previous_chord = chords_.chord_index();
  ONE_POLE(morph_lp_, parameters.morph, 0.1f);
  ONE_POLE(timbre_lp_, parameters.timbre, 0.1f);

  chords_.set_chord(parameters.harmonics);
  if (__builtin_expect(note_ != parameters.note, 0)) {
    note_ = parameters.note;
    settled_ = false;
    // Detune the rounded pitch. Folding this factor into the pitch table
    // changes the phase increment and drifts across successive chords.
    f0_ = NoteToFrequency(note_) * 0.998f;
  }

  {
    float* l = out;
    float* r = aux;
    size_t n = size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    for (; n >= kBlockSize; n -= kBlockSize) {
      // Short stores need low registers.
      static_assert(kBlockSize == 12, "R3 clear");
      __asm__ volatile(
          "[%0+4] = %2\n[%1+4] = %2\n"
          "[%0+8] = %2\n[%1+8] = %2\n"
          "[%0+12] = %2\n[%1+12] = %2\n"
          "[%0+16] = %2\n[%1+16] = %2\n"
          "[%0+20] = %2\n[%1+20] = %2\n"
          "[%0+24] = %2\n[%1+24] = %2\n"
          "[%0+28] = %2\n[%1+28] = %2\n"
          "[%0+32] = %2\n[%1+32] = %2\n"
          "[%0+36] = %2\n[%1+36] = %2\n"
          "[%0+40] = %2\n[%1+40] = %2\n"
          "[%0+44] = %2\n[%1+44] = %2\n"
          "[%0++=48] = %2\n[%1++=48] = %2\n"
          : "+&w"(l), "+&w"(r) : "w"(0.0f) : "memory");
    }
#endif
    for (; n; --n) *l++ = *r++ = 0.0f;
  }

  // A hit reuses only the settled ramps. New targets take the ordinary path.
  steady = false;
  if (__builtin_expect(settled_ && size >= kBlockSize &&
      previous_morph == morph_lp_ && previous_timbre == timbre_lp_ &&
      previous_chord == chords_.chord_index(), 0)) {
    steady = true;
    for (int note = 0; note < kChordNumVoices; ++note) {
      const int bit = 1 << note;
      if (bit & settled_wave_) {
        wavetable_voice_[note].RenderSettled(
            wavetable, cache_, bit & settled_aux_ ? aux : out, size);
      }
      if (bit & settled_divide_) {
        divide_down_voice_[note].RenderSettled(
            bit & settled_aux_ ? aux : out, size);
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
    float frequency[kChordNumVoices * 2];
    float* const wavetable_gain = frequency + kChordNumVoices;
    const int aux_note_mask = chords_.ComputeChordInversion(
        timbre_lp_, frequency, wavetable_gain);

    const float f0 = f0_;
    const auto note_pitch = [&](int note) __attribute__((always_inline)) {
      float note_f0 = f0 * frequency[note];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Round the note pitch before applying the wavetable detune.
      __asm__("" : "+r"(note_f0));
#endif
      return note_f0;
    };

    if (wavetable_only) {
      wave_mask = (1 << kChordNumVoices) - 1;
      settled = RenderWaves(
          frequency, 0, kChordNumVoices, aux_note_mask, out, aux, size);
    } else {
      // Waves wait until the next string, which keeps the order of all sums.
      // The fades start with notes 1 to 4 in turn and end with note 0, so
      // that the waiting notes are always neighbors.
      // Strings with no waves in between share one call as well.
      StringSynthOscillator::Note strings[kChordNumVoices];
      StringSynthOscillator::Note* string = strings;
      int first_wave = 0;
      int last_wave = 0;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
      for (int note = 0; note < kChordNumVoices; ++note) {
        const float note_f0 = note_pitch(note);
        const int bit = 1 << note;
        float* const to = bit & aux_note_mask ? aux : out;
        const float amplitude = wavetable_gain[note];
        float divide_down_amount = FiniteClamp(
            4.0f - note_f0 * 32.0f, 0.0f, 1.0f);
        if (__builtin_expect(morph_lp_ > fade_point[note], 0)) {
          const float wavetable_amount = FiniteMin(
              50.0f * (morph_lp_ - fade_point[note]), 1.0f);
          divide_down_amount *= 1.0f - wavetable_amount;
          wave_mask |= bit;
          wavetable_gain[note] = amplitude * wavetable_amount;
          // Keep the native calls while strings and a second wave overlap.
          settled &= wavetable_voice_[note].first_wave();
          if (first_wave == last_wave) first_wave = note;
          last_wave = note + 1;
        }
        if (first_wave != last_wave &&
            (divide_down_amount || note == kChordNumVoices - 1)) {
          if (string != strings) {
            settled &= StringSynthOscillator::RenderNotes(
                strings, string, drawbars, size);
            string = strings;
          }
          settled &= RenderWaves(
              frequency, first_wave, last_wave, aux_note_mask, out, aux, size);
          first_wave = last_wave;
        }
        if (divide_down_amount) {
          divide_mask |= bit;
          string->frequency = note_f0 * 8.0f;
          string->gain = amplitude * divide_down_amount;
          string->voice = &divide_down_voice_[note];
          string->out = to;
          ++string;
        }
      }
      if (string != strings) {
        settled &= StringSynthOscillator::RenderNotes(
            strings, string, drawbars, size);
      }
    }
    settled &= size && size <= kBlockSize;
    settled_ = settled;
    if (settled) {
      settled_aux_ = aux_note_mask;
      settled_wave_ = wave_mask;
      settled_divide_ = divide_mask;
    }
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  for (; size >= kBlockSize; size -= kBlockSize) {
    static_assert(kBlockSize == 12, "R3 mix");
    float x, y, z;
    const float three = 3.0f;
#define PLAITS_CHORD_MIX(offset, next) \
        "%2 = %0 * %5 (f) #\n%1 = [%3+" #offset "]\n" \
        "[%4+" #offset "] = %2\n" \
        "%2 = %0 + %1 (f)" next \
        "[%3+" #offset "] = %2\n"
    __asm__ volatile(
        "%0 = [%4+0]\n"
        PLAITS_CHORD_MIX(0, " #\n%0 = [%4+4]\n")
        PLAITS_CHORD_MIX(4, " #\n%0 = [%4+8]\n")
        PLAITS_CHORD_MIX(8, " #\n%0 = [%4+12]\n")
        PLAITS_CHORD_MIX(12, " #\n%0 = [%4+16]\n")
        PLAITS_CHORD_MIX(16, " #\n%0 = [%4+20]\n")
        PLAITS_CHORD_MIX(20, " #\n%0 = [%4+24]\n")
        PLAITS_CHORD_MIX(24, " #\n%0 = [%4+28]\n")
        PLAITS_CHORD_MIX(28, " #\n%0 = [%4+32]\n")
        PLAITS_CHORD_MIX(32, " #\n%0 = [%4+36]\n")
        PLAITS_CHORD_MIX(36, " #\n%0 = [%4+40]\n")
        PLAITS_CHORD_MIX(40, " #\n%0 = [%4+44]\n")
        PLAITS_CHORD_MIX(44, "\n")
        : "=&w"(x), "=&w"(y), "=&w"(z)
        : "w"(out), "w"(aux), "r"(three)
        : "cc", "memory");
    out += kBlockSize;
    aux += kBlockSize;
#undef PLAITS_CHORD_MIX
  }
#endif
  for (; size; --size) {
    *out++ += *aux;
    *aux++ *= 3.0f;
  }
}

}  // namespace plaits
