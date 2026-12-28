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

#include <stddef.h>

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
  float* const delay = allocator->Allocate<float>(Ensemble::kSize);
  ensemble_.Init(delay, allocator->Allocate<Ensemble::Taps>());
  notes_ = allocator->Allocate<StringSynthOscillator::Note>(kChordNumNotes);
}

PLAITS_COLD_INIT_ATTR void StringMachineEngine::Reset() {
  chords_.Reset();
  // No control compares equal to this one. The next block sets them all.
  harmonics_ = note_ = timbre_ = __builtin_nanf("");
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

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Start a moving block: Drawbars::Interpolate, the outputs of the four notes,
// and twelve clear frames in the packets with no access of their own.
static __attribute__((always_inline)) inline void StartNotes(
    float morph, StringSynthOscillator::Drawbars* drawbars,
    StringSynthOscillator::Note* notes, float* out, float* aux) {
  // New drawbars have no shared ramp yet.
  static_assert(offsetof(StringSynthOscillator::Drawbars, top) == 16 &&
                offsetof(StringSynthOscillator::Note, out) == 12 &&
                sizeof(StringSynthOscillator::Note) == 16 &&
                kBlockSize == 12 && kChordNumNotes == 4 &&
                kChordNumHarmonics == 3, "R3 drawbar layout");
  register float* l __asm__("r0") = out;
  register float* r __asm__("r1") = aux;
  register uint32_t zero __asm__("r2") = 0;
  register const float* row __asm__("r3") = registrations[0];
  register float index __asm__("r8") = morph;
  register float scale __asm__("r9") = kRegistrationTableSize - 1.001f;
  register StringSynthOscillator::Drawbars* bars __asm__("r12") = drawbars;
  register StringSynthOscillator::Note* to __asm__("r13") = notes;
  __asm__ volatile(
      "r8 = fmax(r8, r2) #\n[r0+0] = r2\n"
      "r8 = r8 * r9 (f) #\n[r1+0] = r2\n"
      "r10 = ftoi(r8) (trunc) #\n[r0+4] = r2\n"
      "r14 = ftof(r8) (trunc) #\n[r1+4] = r2\n"
      "r10 = r10 * 24 #\n[r0+8] = r2\n"
      "r3 = r3 + r10 #\n[r1+8] = r2\n"
      "r14 = r8 - r14 (f) #\n[r0+40] = r2\n"
      "r4 = [r3+0]\n"
      "r5 = [r3+24]\n"
      "r6 = [r3+4]\n"
      "r5 = r5 - r4 (f) #\nr7 = [r3+28]\n"
      "r5 = r5 * r14 (f) #\n[r0+12] = r2\n"
      "r8 = r4 + r5 (f) #\nr4 = [r3+8]\n"
      "r7 = r7 - r6 (f) #\nr5 = [r3+32]\n"
      "r7 = r7 * r14 (f) #\n[r1+12] = r2\n"
      "r9 = r6 + r7 (f) #\nr6 = [r3+12]\n"
      "r5 = r5 - r4 (f) #\nr7 = [r3+36]\n"
      "r5 = r5 * r14 (f) #\n[r0+16] = r2\n"
      "r10 = r4 + r5 (f) #\nr4 = [r3+16]\n"
      "r7 = r7 - r6 (f) #\nr5 = [r3+40]\n"
      "r7 = r7 * r14 (f) #\n[r1+16] = r2\n"
      "r11 = r6 + r7 (f) #\nr6 = [r3+20]\n"
      "r5 = r5 - r4 (f) #\nr7 = [r3+44]\n"
      "r5 = r5 * r14 (f) #\n[r0+20] = r2\n"
      "r4 = r4 + r5 (f) #\n[r1+20] = r2\n"
      "r7 = r7 - r6 (f) #\n[r0+24] = r2\n"
      "r7 = r7 * r14 (f) #\n[r1+24] = r2\n"
      "r7 = r6 + r7 (f) #\n[r0+28] = r2\n"
      "r3 = r12 #\n[r1+28] = r2\n"
      "r4 = r4 - r11 (f) #\n[r0+32] = r2\n"
      "r6 = r10 - r9 (f) #\n[r3+16] = r4\n"
      "r11 = r11 + r11 (f) #\n[r3+20] = r6\n"
      "r6 = r6 + r11 (f) #\n[r1+32] = r2\n"
      "r5 = r7 + r7 (f) #\n[r3+4] = r6\n"
      "r5 = r4 + r5 (f) #\n[r0+36] = r2\n"
      "r7 = r7 ^ 0x80000000 #\n[r3+8] = r5\n"
      "r6 = r9 + r9 (f) #\n[r3+12] = r7\n"
      "r6 = r8 + r6 (f) #\n[r1+36] = r2\n"
      "r4 = r8 #\n[r3+0] = r6\n"
      "r5 = r13 #\n[r3+24] = r4\n"
      "[r1+40] = r2\n"
      "[r0+44] = r2\n"
      "[r1+44] = r2\n"
      "[r5+12] = r0\n"
      "[r5+28] = r1\n"
      "[r5+44] = r0\n"
      "[r5+60] = r1\n"
      : "+r"(row), "+r"(index), "+r"(scale)
      : "r"(l), "r"(r), "r"(zero), "r"(bars), "r"(to)
      : "r4", "r5", "r6", "r7", "r10", "r11", "r14", "cc", "memory");
}
#endif

PLAITS_COMPACT __attribute__((noinline)) void StringMachineEngine::SetChordPitchAndTimbre(
    const EngineParameters& parameters) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  const float note = parameters.note;
  const float timbre = parameters.timbre;
  const int previous_chord = chords_.chord_index();
  harmonics_ = parameters.harmonics;
  // The same control selects the same chord again.
  chords_.set_chord(parameters.harmonics);
  // A new chord or a new note moves the ramps again.
  if (note_ != note || previous_chord != chords_.chord_index()) {
    settled_ = false;
  }
  if (note_ != note || timbre_ != timbre) {
    note_ = note;
    timbre_ = timbre;
    f0_ = NoteToFrequency(note) * 0.998f;
    const float cutoff = 2.2f * f0_ * SemitonesToRatio(120.0f * timbre);
    svf_[0].set_f(cutoff);
    svf_[1].set_f(cutoff * 1.5f);
    ensemble_.Set(__builtin_fabsf(timbre - 0.5f) * 2.0f,
                  0.35f + 0.65f * timbre);
  }
  // Folding the quarter gain into the pitch fade keeps every term
  // scaled by an exact power of two.
  const float* ratios = chords_.ratios();
  for (int i = 0; i < kChordNumNotes; ++i) {
    const float f0 = f0_ * ratios[i];
    const float frequency = f0 * 8.0f;
    notes_[i].frequency = frequency;
    notes_[i].gain = FiniteClamp(1.0f - frequency, 0.0f, 0.25f);
    notes_[i].voice = &divide_down_voice_[i];
  }
}

// Pass through the VCF, then the ensemble.
__attribute__((always_inline)) inline void StringMachineEngine::FilterAndMix(
    float* __restrict out, float* __restrict aux, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  // Write the dry mix into the ensemble delay as each pair is filtered.
  auto mix = [this](const float* __restrict out, const float* __restrict aux,
                    float* __restrict dest, size_t size) {
    float* other = dest + Ensemble::kChannel;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // All sixteen registers are live. Each load and store shares a packet
    // with the arithmetic. Keep the two subtractions in order. The loop
    // mixes six frames, and other sizes start where theirs fit, through a
    // slower jump table.
    float lp0, bp0, lp1, bp1, f0, f1, x;
    uint32_t y = size % 6 * 2;
    static_assert(sizeof(MixSvf) == 12 && offsetof(MixSvf, f_) == 0 &&
                  offsetof(MixSvf, lp_) == 4 && offsetof(MixSvf, bp_) == 8,
                  "R3 filter layout");
    MixSvf* svf = svf_;
    // The states come back in the registers of the inputs.
    uintptr_t left = reinterpret_cast<uintptr_t>(out);
    uintptr_t right = reinterpret_cast<uintptr_t>(aux);
#define PLAITS_VCF_FRAME \
        "%6 = %1 * %11 (f) #\n%4 = [%7++=4]\n" \
        "%0 = %0 + %6 (f) #\n%5 = [%8++=4]\n" \
        "%4 = %4 - %1 (f)\n" \
        "%6 = %3 * %12 (f)\n" \
        "%4 = %4 - %0 (f)\n" \
        "%2 = %2 + %6 (f)\n" \
        "%4 = %4 * %11 (f)\n" \
        "%5 = %5 - %3 (f)\n" \
        "%1 = %1 + %4 (f)\n" \
        "%4 = %0 * %13 (f)\n" \
        "%6 = %2 * %14 (f)\n" \
        "%4 = %4 + %6 (f)\n" \
        "%5 = %5 - %2 (f) #\n[%9++=4] = %4\n" \
        "%4 = %0 * %14 (f)\n" \
        "%6 = %2 * %13 (f)\n" \
        "%6 = %6 + %4 (f)\n" \
        "%5 = %5 * %12 (f) #\n[%10++=4] = %6\n" \
        "%3 = %3 + %5 (f)\n"
    __asm__ volatile(
        "%0 = [%6+4]\n"
        "%1 = [%6+8]\n"
        "%2 = [%6+16]\n"
        "%3 = [%6+20]\n"
        "%11 = [%6+0]\n"
        "%4 = [%6+12]\n"
        "%12 = %4\n"
        "if (%5 == 0) goto .Lvcf_6_%=\n"
        "tbh [%5] ;\n"
        ".Ljts9024%=:\n"
        ".short (.Lvcf_6_%=-.Ljts9024%=)/2\n"
        ".short (.Lvcf_1_%=-.Ljts9024%=)/2\n"
        ".short (.Lvcf_2_%=-.Ljts9024%=)/2\n"
        ".short (.Lvcf_3_%=-.Ljts9024%=)/2\n"
        ".short (.Lvcf_4_%=-.Ljts9024%=)/2\n"
        ".short (.Lvcf_5_%=-.Ljts9024%=)/2\n"
        ".p2align 1, 0x0\n"
        ".Lvcf_6_%=:\n" PLAITS_VCF_FRAME
        ".Lvcf_5_%=:\n" PLAITS_VCF_FRAME
        ".Lvcf_4_%=:\n" PLAITS_VCF_FRAME
        ".Lvcf_3_%=:\n" PLAITS_VCF_FRAME
        ".Lvcf_2_%=:\n" PLAITS_VCF_FRAME
        ".Lvcf_1_%=:\n" PLAITS_VCF_FRAME
        "if (%7 != %15) goto .Lvcf_6_%=\n"
        "%4 = %0\n"
        "%5 = %1\n"
        "%7 = %2\n"
        "%8 = %3\n"
        : "=&r"(lp0), "=&r"(bp0), "=&r"(lp1), "=&r"(bp1),
          "=&w"(x), "+&w"(y), "+&w"(svf),
          "+&w"(left), "+&w"(right), "+&w"(dest), "+&w"(other),
          "=&r"(f0), "=&r"(f1)
        : "r"(0.66f), "r"(0.33f), "r"(out + size)
        : "cc", "memory");
#undef PLAITS_VCF_FRAME
    svf_[0].lp_ = x;
    __builtin_memcpy(&svf_[0].bp_, &y, sizeof(y));
    static_assert(sizeof(left) == sizeof(float), "R3 register size");
    __builtin_memcpy(&svf_[1].lp_, &left, sizeof(left));
    __builtin_memcpy(&svf_[1].bp_, &right, sizeof(right));
#else
    const float f0 = svf_[0].f_, f1 = svf_[1].f_;
    float lp0 = svf_[0].lp_, bp0 = svf_[0].bp_;
    float lp1 = svf_[1].lp_, bp1 = svf_[1].bp_;
    for (; size; --size) {
      lp0 += f0 * bp0;
      lp1 += f1 * bp1;
      bp0 += f0 * ((*out++ - bp0) - lp0);
      bp1 += f1 * ((*aux++ - bp1) - lp1);
      *dest++ = 0.66f * lp0 + 0.33f * lp1;
      *other++ = 0.66f * lp1 + 0.33f * lp0;
    }
    svf_[0].lp_ = lp0; svf_[0].bp_ = bp0;
    svf_[1].lp_ = lp1; svf_[1].bp_ = bp1;
#endif
  };
  ensemble_.ProcessWithInput(out, aux, size, mix);
}

void StringMachineEngine::Render(
    const EngineParameters& parameters,
    float* __restrict out,
    float* __restrict aux,
    size_t size,
    bool* already_enveloped) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  // A morph still on its way moves the ramps again. So do a new chord and a
  // new note below.
  const float previous_morph = morph_lp_;
  ONE_POLE(morph_lp_, parameters.morph, 0.1f);

  if (__builtin_expect(harmonics_ != parameters.harmonics ||
                       note_ != parameters.note ||
                       timbre_ != parameters.timbre, 0)) {
    SetChordPitchAndTimbre(parameters);
  }

  // Alternate the four notes between the two filter inputs.
  steady = false;
  if (__builtin_expect(previous_morph == morph_lp_, 0) && settled_ &&
      size >= kBlockSize) {
    steady = true;
    for (int note = 0; note < kChordNumNotes; ++note) {
      divide_down_voice_[note].RenderSettled(
          note & 1 ? aux : out, size, note < 2);
    }
  } else {
    StringSynthOscillator::Drawbars drawbars;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Other sizes start in a spare block.
    float spare[kBlockSize];
    const bool whole = size == kBlockSize;
    StartNotes(morph_lp_, &drawbars, notes_, whole ? out : spare,
               whole ? aux : spare);
    if (__builtin_expect(!whole, 0)) {
      StringSynthOscillator::Clear(out, size);
      StringSynthOscillator::Clear(aux, size);
#pragma clang loop unroll(disable)
      for (int note = 0; note < kChordNumNotes; ++note) {
        notes_[note].out = note & 1 ? aux : out;
      }
    }
#else
    drawbars.Interpolate(
        FiniteMax(morph_lp_, 0.0f) * (kRegistrationTableSize - 1.001f),
        registrations);
    StringSynthOscillator::Clear(out, size);
    StringSynthOscillator::Clear(aux, size);
#pragma clang loop unroll(full)
    for (int note = 0; note < kChordNumNotes; ++note) {
      notes_[note].out = note & 1 ? aux : out;
    }
#endif
    bool settled = StringSynthOscillator::RenderNotes(
        notes_, notes_ + kChordNumNotes, drawbars, size);
    // Shorter calls can still move a ramp that rests over a full block.
    settled &= size && size <= kBlockSize;
    settled_ = settled;
  }

  FilterAndMix(out, aux, size);
}

}  // namespace plaits
