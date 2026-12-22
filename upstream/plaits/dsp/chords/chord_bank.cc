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
// Chords: wavetable and divide-down organ/string machine.

#include "plaits/dsp/chords/chord_bank.h"

#include "plaits_config.h"
#include "stmlib/dsp/units.h"

namespace plaits {

using namespace stmlib;

#ifdef JON_CHORDS

// Alternative chord table by Jon Butler jonbutler88@gmail.com
/* static */
const float ChordBank::chords_[kChordNumChords][kChordNumNotes] = {
  // Fixed Intervals
  { 0.00f, 0.01f, 11.99f, 12.00f },  // Octave
  { 0.00f, 7.00f,  7.01f, 12.00f },  // Fifth
  // Minor
  { 0.00f, 3.00f,  7.00f, 12.00f },  // Minor
  { 0.00f, 3.00f,  7.00f, 10.00f },  // Minor 7th
  { 0.00f, 3.00f, 10.00f, 14.00f },  // Minor 9th
  { 0.00f, 3.00f, 10.00f, 17.00f },  // Minor 11th
  // Major
  { 0.00f, 4.00f,  7.00f, 12.00f },  // Major
  { 0.00f, 4.00f,  7.00f, 11.00f },  // Major 7th
  { 0.00f, 4.00f, 11.00f, 14.00f },  // Major 9th
  // Colour Chords
  { 0.00f, 5.00f,  7.00f, 12.00f },  // Sus4
  { 0.00f, 2.00f,  9.00f, 16.00f },  // 69
  { 0.00f, 4.00f,  7.00f,  9.00f },  // 6th
  { 0.00f, 7.00f, 16.00f, 23.00f },  // 10th (Spread maj7)
  { 0.00f, 4.00f,  7.00f, 10.00f },  // Dominant 7th
  { 0.00f, 7.00f, 10.00f, 13.00f },  // Dominant 7th (b9)
  { 0.00f, 3.00f,  6.00f, 10.00f },  // Half Diminished
  { 0.00f, 3.00f,  6.00f,  9.00f },  // Fully Diminished
};

#else

/* static */
const float ChordBank::chords_[kChordNumChords][kChordNumNotes] = {
  { 0.00f, 0.01f, 11.99f, 12.00f },  // OCT
  { 0.00f, 7.00f,  7.01f, 12.00f },  // 5
  { 0.00f, 5.00f,  7.00f, 12.00f },  // sus4
  { 0.00f, 3.00f,  7.00f, 12.00f },  // m
  { 0.00f, 3.00f,  7.00f, 10.00f },  // m7
  { 0.00f, 3.00f, 10.00f, 14.00f },  // m9
  { 0.00f, 3.00f, 10.00f, 17.00f },  // m11
  { 0.00f, 2.00f,  9.00f, 16.00f },  // 69
  { 0.00f, 4.00f, 11.00f, 14.00f },  // M9
  { 0.00f, 4.00f,  7.00f, 11.00f },  // M7
  { 0.00f, 4.00f,  7.00f, 12.00f },  // M
};

#endif  // JON_CHORDS

PLAITS_COLD_INIT_ATTR void ChordBank::Init(BufferAllocator* allocator) {
  ratios_ = allocator->Allocate<float>(kChordNumChords * kChordNumNotes);
  note_count_ = allocator->Allocate<int>(kChordNumChords);
  sorted_ratios_ = allocator->Allocate<float>(kChordNumNotes);

  chord_index_quantizer_.Init(kChordNumChords, 0.075f, false);
}

PLAITS_COLD_INIT_ATTR void ChordBank::Reset() {
  for (int i = 0; i < kChordNumChords; ++i) {
    int count = 0;
    for (int j = 0; j < kChordNumNotes; ++j) {
      ratios_[i * kChordNumNotes + j] = SemitonesToRatio(chords_[i][j]);
      if (chords_[i][j] !=  0.01f && chords_[i][j] !=  7.01f && \
          chords_[i][j] != 11.99f && chords_[i][j] != 12.00f) {
        ++count;
      }
    }
    note_count_[i] = count;
  }
  Sort();
}

int ChordBank::ComputeChordInversion(
    float inversion,
    float* ratios,
    float* amplitudes) {
  const float* base_ratio = this->ratios();
  // Bound the rotation before indexing the circular voice order below.
  inversion = std::max(0.0f, std::min(1.0f, inversion));
  inversion *= float(kChordNumNotes * kChordNumVoices);

  MAKE_INTEGRAL_FRACTIONAL(inversion);
  
  // Every rotation advances the same five voice slots, in ring order.
  // The split note takes two slots, an octave apart. All preceding notes
  // have already moved up an octave.
  const int rotation = inversion_integral / kChordNumNotes;
  const int split = inversion_integral % kChordNumNotes;
  static_assert(kChordNumNotes == 4, "Inversion needs four notes");
  static constexpr uint8_t order[] = { 4, 0, 1, 2, 3, 4, 0, 1, 2, 3 };
  const uint8_t* slots = order + (kChordNumVoices - rotation);
  const float low = 0.25f * static_cast<float>(1 << rotation);
  const float high = 2.0f * low;
  const float gain = 0.25f;
  ratios[slots[0]] = base_ratio[0] * high;
  ratios[slots[1]] = split >= 1 ? base_ratio[1] * high : base_ratio[0] * low;
  ratios[slots[2]] = split >= 2 ? base_ratio[2] * high : base_ratio[1] * low;
  ratios[slots[3]] = split >= 3 ? base_ratio[3] * high : base_ratio[2] * low;
  ratios[slots[4]] = base_ratio[3] * low;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(full)
#endif
  for (int i = 0; i < kChordNumVoices; ++i) {
    amplitudes[i] = gain;
  }
  amplitudes[slots[split]] = gain * inversion_fractional;
  amplitudes[slots[split + 1]] = gain * (1.0f - inversion_fractional);
  return (1 << slots[0]) | (split == 0 ? (1 << slots[1]) : 0);
}

}  // namespace plaits
