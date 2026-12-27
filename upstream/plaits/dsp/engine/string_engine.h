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
// Three voices of string synthesis.

#ifndef PLAITS_DSP_ENGINE_STRING_ENGINE_H_
#define PLAITS_DSP_ENGINE_STRING_ENGINE_H_

#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/physical_modelling/string_voice.h"

namespace plaits {

const int kNumStrings = 3;

class StringEngine : public Engine {
 public:
  StringEngine() { }
  ~StringEngine() { }
  
  virtual void Init(stmlib::BufferAllocator* allocator);
  virtual void Reset();
  virtual void LoadUserData(const uint8_t* user_data) { }
  virtual void Render(const EngineParameters& parameters,
      float* out,
      float* aux,
      size_t size,
      bool* already_enveloped);

  // Voice keeps one engine at a time. This is what the original engine
  // still remembers when another model has played: Reset() clears only the
  // delay lines and the state inside their loops.
  //
  // Save before leaving. To return: Init(), RestoreState(), then Reset().
  struct SavedState {
    StringVoice::SavedState voice[kNumStrings];
    float f0[kNumStrings];
    uint8_t active_string;
  };
  void SaveState(SavedState* dest) const;
  void RestoreState(const SavedState& src);

  // Everything Init() allocates, in bytes.
  static const size_t kF0DelaySize = 16;
  static const size_t kScratchBytes = sizeof(float) *
      (kStringRunSize + kNumStrings * String::kLineSize + kF0DelaySize);

 private:
  void RenderRun(const EngineParameters& parameters,
                 float* out, float* aux, size_t size);

  inline float* line(int string) const {
    return lines_ + string * String::kLineSize;
  }

  float* lines_;  // followed by kStringRunSize samples of scratch
  DelayLine<float, kF0DelaySize> f0_delay_;
  StringVoice voice_[kNumStrings];
  float f0_[kNumStrings];
  String::Parameters shared_;
  float last_note_, last_accent_, last_harmonics_, last_timbre_, last_morph_;
  uint8_t active_string_;
  bool cached_;
  
  DISALLOW_COPY_AND_ASSIGN(StringEngine);
};

// The full arena holds the engine, its scratch and one run of raw output.
static_assert(sizeof(StringEngine) + StringEngine::kScratchBytes +
              2 * kStringRunSize * sizeof(float) <= 16384,
              "string engine, scratch and output must fit the full arena");

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_STRING_ENGINE_H_