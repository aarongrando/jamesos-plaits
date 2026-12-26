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

#ifndef PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_CONTROLLER_H_
#define PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_CONTROLLER_H_

#include "plaits/dsp/speech/lpc_speech_synth.h"

#include "stmlib/utils/buffer_allocator.h"

namespace plaits {

class BitStream {
 public:
  constexpr BitStream() : BitStream(nullptr) { }
  constexpr explicit BitStream(const uint8_t* p)
      : p_(p), available_(0), bits_(0) { }

  inline void Init(const uint8_t* p) {
    p_ = p;
    available_ = 0;
    bits_ = 0;
  }

  template<int width>
  inline uint32_t GetBits() {
    const uint32_t bits = GetSerialBits<width>();
    uint32_t value = 0;
    for (int i = 0; i < width; ++i) {
      value = (value << 1) | ((bits >> i) & 1);
    }
    return value;
  }

  // The first bit read lands in bit 0. With at most seven bits left on
  // entry, consume the guaranteed whole bytes and at most one extra byte.
  // No speculative read past the end marker of the last word.
  template<int width>
  constexpr uint32_t GetSerialBits() {
    static_assert(width > 0 && width <= 24, "LPC field width");
    if (width >= 16) {
      const uint32_t lo = p_[0] | (uint32_t(p_[1]) << 8);
      bits_ |= lo << available_;
      available_ += 16;
      p_ += 2;
    } else if (width >= 8) {
      bits_ |= uint32_t(*p_++) << available_;
      available_ += 8;
    }
    if (available_ < width) {
      bits_ |= uint32_t(*p_++) << available_;
      available_ += 8;
    }
    const uint32_t value = bits_ & ((1u << width) - 1u);
    bits_ >>= width;
    available_ -= width;
    return value;
  }

  constexpr const uint8_t* ptr() const { return p_; }

 private:
  const uint8_t* p_;
  int available_;
  uint32_t bits_;

  DISALLOW_COPY_AND_ASSIGN(BitStream);
};

const int kLPCSpeechSynthMaxWords = 32;
const int kLPCSpeechSynthMaxFrames = 1024;
const int kLPCSpeechSynthNumVowels = 5;
const int kLPCSpeechSynthNumConsonants = 10;
const int kLPCSpeechSynthNumPhonemes = \
    kLPCSpeechSynthNumVowels + kLPCSpeechSynthNumConsonants;
const float kLPCSpeechSynthFPS = 40.0f;

struct LPCSpeechSynthWord {
  uint16_t byte;
  uint16_t frame;
};

// Compressed banks contain up to 32 complete words and 1024 frames.
// An optional index contains one entry per word and a final end marker.
struct LPCSpeechSynthWordBankData {
  const uint8_t* data;
  size_t size;
  const LPCSpeechSynthWord* index = nullptr;
  size_t num_words = 0;
};

class LPCSpeechSynthWordBank {
 public:
  LPCSpeechSynthWordBank() { }
  ~LPCSpeechSynthWordBank() { }

  void Init(
      const LPCSpeechSynthWordBankData* word_banks,
      int num_banks,
      stmlib::BufferAllocator* allocator);
  
  bool Load(int index);
  void Reset();
  
  inline int num_frames() const { return num_frames_; }
  inline const LPCSpeechSynth::Frame* frames() const {
    if (state_->pending) Decode(0, num_frames_ - 1);
    return frames_;
  }

  inline void GetWordBoundaries(float address, int* start, int* end) {
    if (num_words_ == 0) {
      *start = *end = -1;
    } else {
      int word = static_cast<int>(address * static_cast<float>(num_words_));
      if (word >= num_words_) {
        word = num_words_ - 1;
      }
      *start = state_->boundaries[word];
      *end = state_->boundaries[word + 1] - 1;
    }
  }
  
 private:
  friend class LPCSpeechSynthController;

  // Playback needs at most two adjacent frames. Keep Load() and frames()
  // eager for callers that request all decoded words.
  inline bool Select(int bank) {
    return bank != loaded_bank_ && SelectNew(bank);
  }
  bool SelectNew(int bank);

  inline const LPCSpeechSynth::Frame* FramesFor(int frame, bool interpolate) const {
    if (frame < first_ready_ || frame + interpolate >= end_ready_) {
      Decode(frame, frame + interpolate);
    }
    return frames_;
  }

  static size_t LoadNextWord(
      const uint8_t* data, LPCSpeechSynth::Frame*& dest);
  void Decode(int first, int last) const;
  
  const LPCSpeechSynthWordBankData* word_banks_;
  
  int num_banks_;
  int loaded_bank_;
  uint16_t num_frames_;
  uint16_t num_words_;
  // Most recent decoded range, so scanning a word requires no search.
  mutable uint16_t first_ready_;
  mutable uint16_t end_ready_;

  struct WordState {
    uint32_t pending;  // One bit per word still to decode.
    uint16_t boundaries[kLPCSpeechSynthMaxWords + 1];
  };
  WordState* state_;
  LPCSpeechSynth::Frame* frames_;
};

class LPCSpeechSynthController {
 public:
  LPCSpeechSynthController() { }
  ~LPCSpeechSynthController() { }
  
  void Init(LPCSpeechSynthWordBank* word_bank);
  
  // A new frame starts on a twelve-sample boundary. Once the trigger
  // and controls have settled, render up to that boundary in one call.
  // A stationary scan can use the whole run. Play the first block of
  // a new frame separately so it sets up the new duration and pitch.
  size_t LimitRun(size_t frames) const {
    if (frames <= kBlockSize) return frames;
    if (!remaining_frame_samples_) {
      return playback_frame_ == -1 ? frames : kBlockSize;
    }
    if (remaining_frame_samples_ >= frames) return frames;
    const size_t boundary =
        (remaining_frame_samples_ + kBlockSize - 1) / kBlockSize * kBlockSize;
    return boundary < frames ? boundary : frames;
  }

  void Render(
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
      size_t size);
  
 private:
  float clock_phase_;
  float sample_[2];
  float next_sample_[2];
  float gain_;
  LPCSpeechSynth synth_;

  int playback_frame_;
  int last_playback_frame_;
  size_t remaining_frame_samples_;

  LPCSpeechSynthWordBank* word_bank_;
  
  static const LPCSpeechSynth::Frame phonemes_[kLPCSpeechSynthNumPhonemes];
  
  DISALLOW_COPY_AND_ASSIGN(LPCSpeechSynthController);
};

};  // namespace plaits

#endif  // PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_CONTROLLER_H_
