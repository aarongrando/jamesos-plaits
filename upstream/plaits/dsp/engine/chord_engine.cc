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
// The gains follow ten places after the pitch ratios.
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
  waves.mask = ((aux_note_mask | (1 << last)) & ((2 << last) - 1)) >> first;
  return ChordWavetableVoice::RenderChord(&waves, wavetable);
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// ChordBank::ComputeChordInversion, which also clears the first block of both
// outputs. Its stores share packets with the arithmetic.
//
// The five notes form a ring that starts at the note r8. Writing each ratio
// here and five places lower saves the wrap, so ratios needs five spare
// places on both sides. The gains follow after those. A note that has moved up
// has exactly twice the ratio of the next one still waiting.
static __attribute__((always_inline)) inline int InvertAndClear(
    float inversion, const float* base, float* ratios, float* out,
    float* aux) {
  static_assert(kBlockSize == 12 && kChordNumNotes == 4, "R3 inversion");
  register uint32_t mask __asm__("r8");
  __builtin_memcpy(&mask, &inversion, sizeof(mask));
  register float* l __asm__("r0") = out;
  register float* r __asm__("r1") = aux;
  register float zero __asm__("r2") = 0.0f;
  register float* to __asm__("r3") = ratios;
  register const float* from __asm__("r4") = base;
  register float gain __asm__("r6") = 0.25f;
  register float steps __asm__("r11") = float(kChordNumNotes * kChordNumVoices);
  register float one __asm__("r12") = 1.0f;
  __asm__ volatile(
      "r8 = fmin(r8, r12) #\n[r0+0] = r2\n"
      "r8 = fmax(r8, r2) #\n[r1+0] = r2\n"
      "r8 = r8 * r11 (f) #\n[r0+4] = r2\n"
      "r9 = ftoi(r8) (trunc) #\n[r1+4] = r2\n"
      "r14 = itof(r9) #\n[r0+8] = r2\n"
      "r10 = r9 & 3 #\n[r1+8] = r2\n"
      "r9 = r9 >> 2 #\n[r0+12] = r2\n"
      "r14 = r8 - r14 (f) #\n[r1+12] = r2\n"
      "r11 = r9 + 125 #\n[r0+16] = r2\n"
      "r15 = r12 - r14 (f) #\n[r1+16] = r2\n"
      "r11 = r11 << 23 #\n[r0+20] = r2\n"
      "r14 = r14 * r6 (f) #\n[r3+40] = r6\n"
      "r15 = r15 * r6 (f) #\n[r3+44] = r6\n"
      "r8 = r9 ^ -1 #\n[r3+48] = r6\n"
      "r8 = r8 + 5 #\n[r3+52] = r6\n"
      "if (r9 == 5) %{\nr8 = 4\n%}\n"
      "r9 = r8 + r10 #\n[r3+56] = r6\n"
      "r13 = r8 << 2 #\nr5 = [r4+0]\n"
      "if (r9 > 4) %{\nr9 = r9 + -5\n%}\n"
      "r12 = r9 + 1 #\nr6 = [r4+4]\n"
      "if (r12 == 5) %{\nr12 = 0\n%}\n"
      "r8 = r2 | (1 << r8) #\nr7 = [r4+8]\n"
      "if (r10 == 0) %{\nr8 = r8 | (1 << r12)\n%}\n"
      "r9 = r9 + 10 #\n[r1+20] = r2\n"
      "r12 = r12 + 10 #\n[r0+24] = r2\n"
      "[r3+r9<<2] = r14\n"
      "[r3+r12<<2] = r15\n"
      "r9 = r5 * r11 (f) #\nr5 = [r4+12]\n"
      "r3 = r3 + r13 #\n[r1+24] = r2\n"
      "r12 = r6 * r11 (f) #\n[r0+28] = r2\n"
      "r13 = r7 * r11 (f) #\n[r1+28] = r2\n"
      "r14 = r5 * r11 (f) #\n[r0+32] = r2\n"
      "r7 = r9 + r9 (f) #\n[r1+32] = r2\n"
      "r5 = r12 + r12 (f) #\n[r0+36] = r2\n"
      "if (r10 == 0) %{\nr5 = r9\n%}\n"
      "r6 = r13 + r13 (f) #\n[r3+0] = r7\n"
      "if (r10 < 2) %{\nr6 = r12\n%}\n"
      "r7 = r14 + r14 (f) #\n[r3+-20] = r7\n"
      "if (r10 < 3) %{\nr7 = r13\n%}\n"
      "r4 = r14 #\n[r3+4] = r5\n"
      "[r1+36] = r2\n"
      "[r0+40] = r2\n"
      "[r1+40] = r2\n"
      "[r0+44] = r2\n"
      "[r1+44] = r2\n"
      "[r3+8] = r6\n"
      "[r3+12] = r7\n"
      "[r3+16] = r4\n"
      "[r3+-16] = r5\n"
      "[r3+-12] = r6\n"
      "[r3+-8] = r7\n"
      "[r3+-4] = r4\n"
      : "+r"(mask), "+r"(to), "+r"(from), "+r"(gain), "+r"(steps), "+r"(one)
      : "r"(l), "r"(r), "r"(zero)
      : "r5", "r7", "r9", "r10", "r13", "r14", "r15", "cc", "memory");
  return mask;
}

// All five notes as strings, without those above the range.
static __attribute__((always_inline)) inline StringSynthOscillator::Note*
PrepareStrings(
    StringSynthOscillator::Note* strings, StringSynthOscillator* voices,
    const float* ratios, float f0, int aux_mask, float* out, float* aux) {
  static_assert(sizeof(StringSynthOscillator) == 28 &&
                sizeof(StringSynthOscillator::Note) == 16, "R3 strings");
  register uint32_t mask __asm__("r0") = aux_mask | (1 << kChordNumVoices);
  register StringSynthOscillator::Note* to __asm__("r1") = strings;
  register const float* from __asm__("r2") = ratios;
  register StringSynthOscillator* voice __asm__("r4") = voices;
  register float zero __asm__("r9") = 0.0f;
  // A power of two scales the rounded product exactly.
  register float note __asm__("r10") = f0 * 8.0f;
  register float* right __asm__("r11") = aux;
  register float four __asm__("r13") = 4.0f;
  register float one __asm__("r14") = 1.0f;
  register float* left __asm__("r15") = out;
  __asm__ volatile(
      ".Lchord_string%=:\n"
      "r7 = r15 #\nr5 = [r2++=4]\n"
      "if ((r0 & 1) != 0) %{\nr7 = r11\n%}\n"
      "r5 = r5 * r10 (f) #\nr3 = [r2+36]\n"
      "r8 = r5 * r13 (f) #\n[r1+8] = r4\n"
      "[r1+12] = r7\n"
      "r8 = r13 - r8 (f) #\n[r1+0] = r5\n"
      "r4 = r4 + 28\n"
      "r8 = fmax(r8, r9)\n"
      "r8 = fmin(r8, r14)\n"
      "r6 = r3 * r8 (f)\n"
      "r0 = r0 >> 1 #\n[r1+4] = r6\n"
      "if (r8 != 0) %{\nr1 = r1 + 16\n%}\n"
      "if (r0 != 1) goto .Lchord_string%=\n"
      : "+r"(mask), "+r"(to), "+r"(from), "+r"(voice)
      : "r"(zero), "r"(note), "r"(right), "r"(four), "r"(one),
        "r"(left)
      : "r3", "r5", "r6", "r7", "r8", "cc", "memory");
  return to;
}
#endif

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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static_assert(__builtin_offsetof(EngineParameters, morph) ==
                    __builtin_offsetof(EngineParameters, timbre) + 4 &&
                __builtin_offsetof(EngineParameters, harmonics) ==
                    __builtin_offsetof(EngineParameters, timbre) + 8,
                "R3 controls");
  const bool moved = chords_.SmoothAndSet(&parameters.timbre, &morph_lp_);
#else
  const float previous_morph = morph_lp_;
  const float previous_timbre = timbre_lp_;
  const int previous_chord = chords_.chord_index();
  ONE_POLE(morph_lp_, parameters.morph, 0.1f);
  ONE_POLE(timbre_lp_, parameters.timbre, 0.1f);

  chords_.set_chord(parameters.harmonics);
  const bool moved = previous_morph != morph_lp_ ||
      previous_timbre != timbre_lp_ || previous_chord != chords_.chord_index();
#endif
  if (__builtin_expect(note_ != parameters.note, 0)) {
    note_ = parameters.note;
    settled_ = false;
    // Detune the rounded pitch. Folding this factor into the pitch table
    // changes the phase increment and drifts across successive chords.
    f0_ = NoteToFrequency(note_) * 0.998f;
  }

  // A hit reuses only the settled ramps. New targets take the ordinary path.
  steady = settled_ & (size >= kBlockSize) & !moved;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  const bool invert = !steady && size >= kBlockSize;
  const size_t done = invert ? kBlockSize : 0;
#else
  const size_t done = 0;
#endif
  if (__builtin_expect(!steady && size != done, 0)) {
    StringSynthOscillator::Clear(out + done, size - done);
    StringSynthOscillator::Clear(aux + done, size - done);
  }

  if (__builtin_expect(steady, 0)) {
    // The first string of a channel needs no clear frames.
    bool fresh[2] = { true, true };
    for (int note = 0; note < kChordNumVoices; ++note) {
      const int bit = 1 << note;
      const int channel = bit & settled_aux_ ? 1 : 0;
      float* const to = channel ? aux : out;
      if (bit & settled_wave_) {
        if (fresh[channel]) StringSynthOscillator::Clear(to, size);
        fresh[channel] = false;
        wavetable_voice_[note].RenderSettled(wavetable, cache_, to, size);
      }
      if (bit & settled_divide_) {
        divide_down_voice_[note].RenderSettled(to, size, fresh[channel]);
        fresh[channel] = false;
      }
    }
    if (fresh[0]) StringSynthOscillator::Clear(out, size);
    if (fresh[1]) StringSynthOscillator::Clear(aux, size);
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
    float ring[kChordNumVoices * 4];
    float* const frequency = ring + kChordNumVoices;
    float* const wavetable_gain = frequency + 2 * kChordNumVoices;
    int aux_note_mask;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(invert, 1)) {
      aux_note_mask = InvertAndClear(
          timbre_lp_, chords_.ratios(), frequency, out, aux);
    } else
#endif
    {
      aux_note_mask = chords_.ComputeChordInversion(
          timbre_lp_, frequency, wavetable_gain);
    }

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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    } else if (morph_lp_ <= fade_point[1]) {
      // No fade has started, so there are only strings.
      StringSynthOscillator::Note strings[kChordNumVoices];
      StringSynthOscillator::Note* const end = PrepareStrings(
          strings, divide_down_voice_, frequency, f0, aux_note_mask, out, aux);
      if (end != strings) {
        settled = StringSynthOscillator::RenderNotes(
            strings, end, drawbars, size);
      }
      if (settled) {
        for (const StringSynthOscillator::Note* n = strings; n != end; ++n) {
          divide_mask |= 1 << (n->voice - divide_down_voice_);
        }
      }
#endif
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
  for (; __builtin_expect(size, 0); --size) {
    *out++ += *aux;
    *aux++ *= 3.0f;
  }
}

}  // namespace plaits
