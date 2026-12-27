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
// Chord bank shared by several engines.

#ifndef PLAITS_DSP_CHORDS_CHORD_BANK_H_
#define PLAITS_DSP_CHORDS_CHORD_BANK_H_

#include "stmlib/dsp/hysteresis_quantizer.h"

#include "stmlib/utils/buffer_allocator.h"

#include <algorithm>

namespace plaits {

const int kChordNumNotes = 4;
const int kChordNumVoices = kChordNumNotes + 1;

// #define JON_CHORDS

#ifdef JON_CHORDS
const int kChordNumChords = 17;
#else
const int kChordNumChords = 11;
#endif  // JON_CHORDS

class ChordBank {
 public:
  ChordBank() { }
  ~ChordBank() { }
  
  void Init(stmlib::BufferAllocator* allocator);
  void Reset();
  
  int ComputeChordInversion(
      float inversion, float* ratios, float* amplitudes);
  
  inline void Sort() {
    for (int i = 0; i < kChordNumNotes; ++i) {
      float r = ratio(i);
      while (r > 2.0f) {
        r *= 0.5f;
      }
      sorted_ratios_[i] = r;
    }
    std::sort(&sorted_ratios_[0], &sorted_ratios_[kChordNumNotes]);
  }
  
  inline void set_chord(float parameter) {
    chord_index_quantizer_.Process(parameter * 1.02f);
  }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Smooth morph and timbre by a tenth, like ONE_POLE, and set the chord.
  // The controls are timbre, morph and harmonics, and lp holds morph and
  // timbre. Return whether any of the three has changed.
  __attribute__((always_inline)) inline bool SmoothAndSet(
      const float* controls, float* lp) {
    register uint32_t from __asm__("r0") = reinterpret_cast<uintptr_t>(controls);
    register float* to __asm__("r1") = lp;
    register void* quantizer __asm__("r2") = &chord_index_quantizer_;
    register uint32_t changed __asm__("r4");
    register float tenth __asm__("r8") = 0.1f;
    register float range __asm__("r11") = 1.02f;
    register float half __asm__("r12") = 0.5f;
    __asm__ volatile(
        "r3 = [r0+4]\n"
        "r4 = [r1+0]\n"
        "r5 = [r0+0]\n"
        "r9 = r3 - r4 (f) #\nr6 = [r1+4]\n"
        "r9 = r9 * r8 (f) #\nr7 = [r0+8]\n"
        "r10 = r5 - r6 (f) #\nr3 = [r2+8]\n"
        "r10 = r10 * r8 (f) #\nr0 = [r2+12]\n"
        "r5 = r4 + r9 (f)\n"
        "r9 = r6 + r10 (f)\n"
        "r4 = r4 ^ r5 #\n[r1+0] = r5\n"
        "r5 = r9\n"
        "r6 = r6 ^ r9 #\n[r1+4] = r5\n"
        "r4 = r4 | r6 #\nr5 = [r2+16]\n"
        "r7 = r7 * r11 (f) #\nr6 = [r2+4]\n"
        "r7 = r7 * r3 (f)\n"
        "r9 = itof(r5)\n"
        "r7 = r7 + r0 (f) #\nr0 = [r2+0]\n"
        "r10 = r6 ^ 0x80000000\n"
        "iff (r7 > r9) %{\nr6 = r10\n%}\n"
        "r7 = r7 + r6 (f)\n"
        "r7 = r7 + r12 (f)\n"
        "r0 = r0 + -1\n"
        "r7 = ftoi(r7) (trunc)\n"
        "r3 = 0\n"
        "r7 = smin(r7, r0)\n"
        "r7 = smax(r7, r3)\n"
        "r5 = r5 ^ r7 #\n[r2+16] = r7\n"
        "r4 = r4 | r5\n"
        : "+r"(from), "=r"(changed)
        : "r"(to), "r"(quantizer), "r"(tenth), "r"(range), "r"(half)
        : "r3", "r5", "r6", "r7", "r9", "r10", "cc", "memory");
    return changed != 0;
  }
#endif

  inline int chord_index() const {
    return chord_index_quantizer_.quantized_value();
  }
  
  inline const float* ratios() const {
    return &ratios_[chord_index() * kChordNumNotes];
  }

  inline float ratio(int note) const {
    return ratios_[chord_index() * kChordNumNotes + note];
  }

  inline float sorted_ratio(int note) const {
    return sorted_ratios_[note];
  }
  
  inline int num_notes() const {
    return note_count_[chord_index()];
  }

 private:
  stmlib::HysteresisQuantizer2 chord_index_quantizer_;
  
  float* ratios_;
  float* sorted_ratios_;
  int* note_count_;
  
  static const float chords_[kChordNumChords][kChordNumNotes];
  
  DISALLOW_COPY_AND_ASSIGN(ChordBank);
};

}  // namespace plaits

#endif  // PLAITS_DSP_CHORDS_CHORD_BANK_H_