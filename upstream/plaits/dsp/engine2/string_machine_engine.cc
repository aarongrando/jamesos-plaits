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
// Drawbars::Interpolate. The packets with no access of their own clear
// twelve frames.
static __attribute__((always_inline)) inline void InterpolateAndClear(
    float index, StringSynthOscillator::Drawbars* drawbars, float* clear) {
#pragma clang fp reassociate(off)
  MAKE_INTEGRAL_FRACTIONAL(index);
  // This path fills the drawbars directly. Invalidate the shared ramp
  // just as Drawbars::Interpolate does on a new registration.
  drawbars->key = StringSynthOscillator::Drawbars::kNoRamp;
  const float* row = registrations[index_integral];
  float a, b, c, d, r0, r1, r2, r3;
  __asm__ volatile(
      "%0 = [%9+0]\n"
      "%1 = [%9+24]\n"
      "%2 = [%9+4]\n"
      "%1 = %1 - %0 (f) #\n%3 = [%9+28]\n"
      "%1 = %1 * %11 (f) #\n[%8++=4] = %12\n"
      "%4 = %0 + %1 (f) #\n%0 = [%9+8]\n"
      "%3 = %3 - %2 (f) #\n%1 = [%9+32]\n"
      "%3 = %3 * %11 (f) #\n[%8++=4] = %12\n"
      "%5 = %2 + %3 (f) #\n%2 = [%9+12]\n"
      "%1 = %1 - %0 (f) #\n%3 = [%9+36]\n"
      "%1 = %1 * %11 (f) #\n[%8++=4] = %12\n"
      "%6 = %0 + %1 (f) #\n%0 = [%9+16]\n"
      "%3 = %3 - %2 (f) #\n%1 = [%9+40]\n"
      "%3 = %3 * %11 (f) #\n[%8++=4] = %12\n"
      "%7 = %2 + %3 (f) #\n%2 = [%9+20]\n"
      "%1 = %1 - %0 (f) #\n%3 = [%9+44]\n"
      "%1 = %1 * %11 (f) #\n[%8++=4] = %12\n"
      "%0 = %0 + %1 (f) #\n[%8++=4] = %12\n"
      "%3 = %3 - %2 (f) #\n[%8++=4] = %12\n"
      "%3 = %3 * %11 (f) #\n[%8++=4] = %12\n"
      "%3 = %2 + %3 (f) #\n[%8++=4] = %12\n"
      "%0 = %0 - %7 (f) #\n[%8++=4] = %12\n"
      "%2 = %6 - %5 (f) #\n[%10+16] = %0\n"
      "%7 = %7 + %7 (f) #\n[%10+20] = %2\n"
      "%2 = %2 + %7 (f) #\n[%8++=4] = %12\n"
      "%1 = %3 + %3 (f) #\n[%10+4] = %2\n"
      "%1 = %0 + %1 (f) #\n[%8++=4] = %12\n"
      "%3 = %3 ^ 0x80000000 #\n[%10+8] = %1\n"
      "%2 = %5 + %5 (f) #\n[%10+12] = %3\n"
      "%2 = %4 + %2 (f)\n"
      "%0 = %4 #\n[%10+0] = %2\n"
      "[%10+24] = %0\n"
      : "=&w"(a), "=&w"(b), "=&w"(c), "=&w"(d),
        "=&r"(r0), "=&r"(r1), "=&r"(r2), "=&r"(r3), "+&w"(clear)
      : "w"(row), "w"(drawbars), "r"(index_fractional), "w"(0)
      : "cc", "memory");
  static_assert(offsetof(StringSynthOscillator::Drawbars, top) == 16 &&
                kChordNumHarmonics == 3, "R3 drawbar layout");
}
#endif

static __attribute__((noinline)) void Clear(float* l, float* r, size_t n) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  for (; n >= kBlockSize; n -= kBlockSize) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < kBlockSize; ++i) *l++ = *r++ = 0.0f;
  }
#endif
  for (; n; --n) *l++ = *r++ = 0.0f;
}

__attribute__((noinline)) void StringMachineEngine::SetChordPitchAndTimbre(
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
    // mixes six frames, and other sizes start where theirs fit.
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
  if (__builtin_expect(settled_ && size >= kBlockSize &&
      previous_morph == morph_lp_, 0)) {
    steady = true;
    for (int note = 0; note < kChordNumNotes; ++note) {
      divide_down_voice_[note].RenderSettled(
          note & 1 ? aux : out, size, note < 2);
    }
  } else {
    StringSynthOscillator::Drawbars drawbars;
    const float registration =
        FiniteMax(morph_lp_, 0.0f) * (kRegistrationTableSize - 1.001f);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Shorter calls clear their few frames below.
    float unused[kBlockSize];
    const size_t cleared = __builtin_expect(size >= kBlockSize, 1)
        ? size_t(kBlockSize) : 0;
    InterpolateAndClear(registration, &drawbars, cleared ? out : unused);
    if (cleared) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) aux[i] = 0.0f;
    }
    if (__builtin_expect(size != kBlockSize, 0)) {
      Clear(out + cleared, aux + cleared, size - cleared);
    }
#else
    drawbars.Interpolate(registration, registrations);
    Clear(out, aux, size);
#endif

#pragma clang loop unroll(full)
    for (int note = 0; note < kChordNumNotes; ++note) {
      notes_[note].out = note & 1 ? aux : out;
    }
    bool settled = StringSynthOscillator::RenderNotes(
        notes_, notes_ + kChordNumNotes, drawbars, size);
    // Shorter calls can still move a ramp that rests over a full block.
    settled &= size && size <= kBlockSize;
    settled_ = settled;
  }

  FilterAndMix(out, aux, size);
}

}  // namespace plaits
