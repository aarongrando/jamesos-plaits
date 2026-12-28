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
// Feeds frames to the LPC10 speech synth.

#include "plaits/dsp/speech/lpc_speech_synth_controller.h"

#include <algorithm>

#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

namespace {

// In the TI stream each field arrives most significant bit first, but the
// first bit is at the low end of a byte. Put the tables in wire order at
// compile time so a frame needs no bit reversals.
template<typename T, size_t N>
struct SerialTable {
  static_assert(N && !(N & (N - 1)), "LPC lookup table size");
  T values[N];

  constexpr SerialTable(const T (&source)[N]) : values{} {
    for (size_t i = 0; i < N; ++i) {
      size_t index = 0;
      for (size_t bit = 1; bit < N; bit <<= 1) {
        index = 2 * index + ((i & bit) != 0);
      }
      values[i] = source[index];
    }
  }

  constexpr T operator[](size_t i) const { return values[i]; }
};

constexpr SerialTable<uint8_t, 16> energy_lut_({
  0x00, 0x02, 0x03, 0x04, 0x05, 0x07, 0x0a, 0x0f,
  0x14, 0x20, 0x29, 0x39, 0x51, 0x72, 0xa1, 0xff
});

constexpr SerialTable<uint8_t, 64> period_lut_({
  0, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 45, 47, 49, 51, 53,
 54, 57, 59, 61, 63, 66, 69, 71, 73, 77, 79, 81, 85, 87, 92, 95, 99,
 102, 106, 110, 115, 119, 123, 128, 133, 138, 143, 149, 154, 160
});

constexpr SerialTable<int16_t, 32> k0_lut_({
  -32064, -31872, -31808, -31680, -31552, -31424, -31232, -30848,
  -30592, -30336, -30016, -29696, -29376, -28928, -28480, -27968,
  -26368, -24256, -21632, -18368, -14528, -10048,  -5184,      0,
    5184,  10048,  14528,  18368,  21632,  24256,  26368,  27968
});

constexpr SerialTable<int16_t, 32> k1_lut_({
  -20992, -19328, -17536, -15552, -13440, -11200,  -8768,  -6272,
  -3712,   -1088,   1536,   4160,   6720,   9216,  11584,  13824,
  15936,   17856,  19648,  21248,  22656,  24000,  25152,  26176,
  27072,   27840,  28544,  29120,  29632,  30080,  30464,  32384
});

constexpr SerialTable<int8_t, 16> k2_lut_({
-110, -97, -83, -70, -56, -43, -29, -16, -2, 11, 25, 38, 52, 65, 79, 92
});

constexpr SerialTable<int8_t, 16> k3_lut_({
-82, -68, -54, -40, -26, -12, 1, 15, 29, 43, 57, 71, 85, 99, 113, 126
});

constexpr SerialTable<int8_t, 16> k4_lut_({
 -82, -70, -59, -47, -35, -24, -12, -1, 11, 23, 34, 46, 57, 69, 81, 92
});

constexpr SerialTable<int8_t, 16> k5_lut_({
  -64, -53, -42, -31, -20, -9, 3, 14, 25, 36, 47, 58, 69, 80, 91, 102
});

constexpr SerialTable<int8_t, 16> k6_lut_({
  -77, -65, -53, -41, -29, -17, -5, 7, 19, 31, 43, 55, 67, 79, 90, 102
});

constexpr SerialTable<int8_t, 8> k7_lut_({
-64, -40, -16, 7, 31, 55, 79, 102
});

constexpr SerialTable<int8_t, 8> k8_lut_({
  -64, -44, -24, -4, 16, 37, 57, 77
});

constexpr SerialTable<int8_t, 8> k9_lut_({
  -51, -33, -15, 4, 22, 32, 59, 77
});

}  // namespace

PLAITS_COLD_INIT_ATTR void LPCSpeechSynthWordBank::Init(
    const LPCSpeechSynthWordBankData* word_banks,
    int num_banks,
    BufferAllocator* allocator) {
  word_banks_ = word_banks;
  num_banks_ = num_banks;
  frames_ = allocator->Allocate<LPCSpeechSynth::Frame>(
      kLPCSpeechSynthMaxFrames);
  state_ = allocator->Allocate<WordState>();
  Reset();
}

void LPCSpeechSynthWordBank::Reset() {
  loaded_bank_ = -1;
  state_->pending = 0;
  num_frames_ = 0;
  num_words_ = 0;
  first_ready_ = end_ready_ = 0;
}

size_t LPCSpeechSynthWordBank::LoadNextWord(
    const uint8_t* data, LPCSpeechSynth::Frame*& dest) {
  BitStream bitstream(data);
  // A repeat or silent frame inherits coefficients from this word alone.
  const LPCSpeechSynth::Frame initial = {};
  const LPCSpeechSynth::Frame* previous = &initial;
  while (true) {
    const uint32_t energy = bitstream.GetSerialBits<4>();
    if (energy == 15) break;
    LPCSpeechSynth::Frame& frame = *dest;
    if (energy == 0) {
      frame = *previous;
      frame.energy = 0;
    } else {
      const uint32_t header = bitstream.GetSerialBits<7>();
      const uint32_t period = header >> 1;
      const bool repeat = header & 1;
      if (repeat) {
        frame = *previous;
      } else {
        const uint32_t low = bitstream.GetSerialBits<18>();
        frame.k0 = k0_lut_[low & 31];
        frame.k1 = k1_lut_[(low >> 5) & 31];
        frame.k2 = k2_lut_[(low >> 10) & 15];
        frame.k3 = k3_lut_[low >> 14];
        if (period) {
          const uint32_t high = bitstream.GetSerialBits<21>();
          frame.k4 = k4_lut_[high & 15];
          frame.k5 = k5_lut_[(high >> 4) & 15];
          frame.k6 = k6_lut_[(high >> 8) & 15];
          frame.k7 = k7_lut_[(high >> 12) & 7];
          frame.k8 = k8_lut_[(high >> 15) & 7];
          frame.k9 = k9_lut_[high >> 18];
        } else {
          frame.k4 = previous->k4;
          frame.k5 = previous->k5;
          frame.k6 = previous->k6;
          frame.k7 = previous->k7;
          frame.k8 = previous->k8;
          frame.k9 = previous->k9;
        }
      }
      frame.period = period_lut_[period];
      frame.energy = energy_lut_[energy];
    }
    previous = dest++;
  }
  return bitstream.ptr() - data;
}

__attribute__((noinline))
void LPCSpeechSynthWordBank::Decode(int first, int last) const {
  if (!state_->pending) return;
  const auto& data = word_banks_[loaded_bank_];
  int word = 0;
  while (word + 1 < num_words_ && state_->boundaries[word + 1] <= first) ++word;
  first_ready_ = state_->boundaries[word];
  do {
    const uint32_t mask = 1u << word;
    if (state_->pending & mask) {
      auto* dest = frames_ + state_->boundaries[word];
      LoadNextWord(data.data + data.index[word].byte, dest);
      state_->pending &= ~mask;
    }
    ++word;
  } while (word < num_words_ && state_->boundaries[word] <= last);
  end_ready_ = state_->boundaries[word];
}

bool LPCSpeechSynthWordBank::Load(int bank) {
  const bool changed = Select(bank);
  if (state_->pending) Decode(0, num_frames_ - 1);
  return changed;
}

bool LPCSpeechSynthWordBank::SelectNew(int bank) {
  if (bank < 0 || bank >= num_banks_) {
    return false;
  }
  const auto& data = word_banks_[bank];
  if (data.index && data.num_words > kLPCSpeechSynthMaxWords) return false;
  loaded_bank_ = bank;
  first_ready_ = 0;
  if (data.index) {
    end_ready_ = 0;
    num_words_ = data.num_words;
    for (int i = 0; i <= num_words_; ++i) {
      state_->boundaries[i] = data.index[i].frame;
    }
    num_frames_ = state_->boundaries[num_words_];
    state_->pending = num_words_ == 32 ? ~0u : (1u << num_words_) - 1;
  } else {
    // User-provided compressed banks may have no precomputed index.
    state_->pending = 0;
    num_words_ = 0;
    auto* dest = frames_;
    for (const uint8_t* p = data.data; p < data.data + data.size;) {
      if (num_words_ == kLPCSpeechSynthMaxWords) {
        Reset();
        return false;
      }
      state_->boundaries[num_words_++] = dest - frames_;
      p += LoadNextWord(p, dest);
    }
    num_frames_ = dest - frames_;
    end_ready_ = num_frames_;
    state_->boundaries[num_words_] = num_frames_;
  }
  return true;
}

void LPCSpeechSynthController::Init(LPCSpeechSynthWordBank* word_bank) {
  word_bank_ = word_bank;
  
  clock_phase_ = 0.0f;
  playback_frame_ = -1;
  last_playback_frame_ = -1;
  remaining_frame_samples_ = 0;

  fill(&sample_[0], &sample_[2], 0.0f);
  fill(&next_sample_[0], &next_sample_[2], 0.0f);

  gain_ = 0.0f;
  
  synth_.Init();
}

void LPCSpeechSynthController::Render(
    bool free_running,
    bool trigger,
    int bank,
    float frequency,
    float prosody_amount,
    float speed,
    float address,
    float formant_shift,
    float gain,
    float* excitation,
    float* output,
    size_t size) {
  // Out of line (only caller: SpeechEngine); free running means an unpatched
  // trigger, which this firmware never produces (plaits_config.h).
  free_running = false;
  const float rate_ratio = SemitonesToRatio((formant_shift - 0.5f) * 36.0f);
  const float rate = rate_ratio / 6.0f;
  
  // All utterances have been normalized for an average f0 of 100 Hz.
  const float pitch_shift = frequency / \
      (rate_ratio * kLPCSpeechSynthDefaultF0 / kCorrectedSampleRate);

  if (bank != -1) {
    bool reset_everything = word_bank_->Select(bank);
    if (reset_everything) {
      playback_frame_ = -1;
      last_playback_frame_ = -1;
    }
  }
  
  const int num_frames = bank == -1
      ? kLPCSpeechSynthNumVowels
      : word_bank_->num_frames();

  if (trigger) {
    if (bank == -1) {
      // Pick a pseudo-random consonant, and play it for the duration of a
      // frame.
      int r = (address + 3.0f * formant_shift + 7.0f * frequency) * 8.0f;
      playback_frame_ = (r % kLPCSpeechSynthNumConsonants);
      playback_frame_ += kLPCSpeechSynthNumVowels;
      last_playback_frame_ = playback_frame_ + 1;
    } else {
      word_bank_->GetWordBoundaries(
          address,
          &playback_frame_,
          &last_playback_frame_);
    }
    remaining_frame_samples_ = 0;
  }
  
  // A held note can switch from a word to phonemes without a trigger.
  // Finish the current frame, then scan if its successor is out of range.
  if (remaining_frame_samples_ == 0 && bank == -1 &&
      playback_frame_ >= kLPCSpeechSynthNumPhonemes) {
    playback_frame_ = -1;
  }

  if (playback_frame_ == -1 && remaining_frame_samples_ == 0) {
    const float position = address * (static_cast<float>(num_frames) - 1.0001f);
    const auto* frames = bank == -1 ? phonemes_ :
        word_bank_->FramesFor(static_cast<int>(position), true);
    synth_.PlayFrame(frames, position, true);
  } else {
    if (remaining_frame_samples_ == 0) {
      const auto* frames = bank == -1 ? phonemes_ :
          word_bank_->FramesFor(playback_frame_, false);
      synth_.PlayFrame(frames, float(playback_frame_), false);
      // Time stretch affects only the duration of a newly started frame.
      const float time_stretch = SemitonesToRatio(-speed * 24.0f +
          (formant_shift < 0.4f ? (formant_shift - 0.4f) * -45.0f
              : (formant_shift > 0.6f ? (formant_shift - 0.6f) * -45.0f : 0.0f)));
      remaining_frame_samples_ = kSampleRate / kLPCSpeechSynthFPS * \
          time_stretch;
      ++playback_frame_;
      if (playback_frame_ >= last_playback_frame_) {
        bool back_to_scan_mode = bank == -1 || free_running;
        playback_frame_ = back_to_scan_mode ? -1 : last_playback_frame_;
      }
    }
    remaining_frame_samples_ -= min(size, remaining_frame_samples_);
  }
  
  // PlayFrame is the only operation that changes the LPC pitch within a block.
  const float f = synth_.ExcitationFrequency(prosody_amount, pitch_shift);
  ParameterInterpolator gain_modulation(&gain_, gain, size);
  const bool steady = gain_modulation.subsample(1.0f) == gain_;
  
  float clock_phase = clock_phase_;
  float pending[2] = {next_sample_[0], next_sample_[1]};
  // Hold the last LPC output in registers between clock ticks.
  float last[2] = {sample_[0], sample_[1]};
  // Clock ticks carry a BLEP into only the next output. After
  // that, a steady gain repeats the same two samples until the next tick.
  // Only the lattice exciter draws random samples during this loop.
  uint32_t rng = Random::state();
  while (size) {
    float this_sample[2] = {pending[0], pending[1]};
    pending[0] = pending[1] = 0.0f;
    clock_phase += rate;
    if (clock_phase >= 1.0f) {
      clock_phase -= 1.0f;
      float reset_time = clock_phase / rate;
      float new_sample[2];
      new_sample[1] = synth_.GenerateWithState(f, &rng, &new_sample[0]);
      
      float discontinuity[2] = {
        new_sample[0] - last[0],
        new_sample[1] - last[1]
      };
      this_sample[0] += discontinuity[0] * ThisBlepSample(reset_time);
      pending[0] += discontinuity[0] * NextBlepSample(reset_time);
      this_sample[1] += discontinuity[1] * ThisBlepSample(reset_time);
      pending[1] += discontinuity[1] * NextBlepSample(reset_time);
      copy(&new_sample[0], &new_sample[2], &last[0]);
    }
    pending[0] += last[0];
    pending[1] += last[1];
    const float level = gain_modulation.Next();
    *excitation++ = this_sample[0] * level;
    *output++ = this_sample[1] * level;
    --size;
    if (steady && size && clock_phase + rate < 1.0f) {
      clock_phase += rate;
      *excitation++ = pending[0] * level;
      *output++ = pending[1] * level;
      --size;
      pending[0] = 0.0f + last[0];
      pending[1] = 0.0f + last[1];
      const float a = pending[0] * level;
      const float b = pending[1] * level;
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
      while (size && clock_phase + rate < 1.0f) {
        clock_phase += rate;
        *excitation++ = a;
        *output++ = b;
        --size;
      }
    }
  }
  Random::Seed(rng);
  sample_[0] = last[0];
  sample_[1] = last[1];
  next_sample_[0] = pending[0];
  next_sample_[1] = pending[1];
  clock_phase_ = clock_phase;
}

}  // namespace plaits
