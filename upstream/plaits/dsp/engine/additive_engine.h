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
// Additive synthesis with 24+8 partials.

#ifndef PLAITS_DSP_ENGINE_ADDITIVE_ENGINE_H_
#define PLAITS_DSP_ENGINE_ADDITIVE_ENGINE_H_

#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/oscillator/harmonic_oscillator.h"

namespace plaits {
  
class AdditiveEngine : public Engine {
 public:
  AdditiveEngine() { }
  ~AdditiveEngine() { }

  using SavedState = HarmonicOscillator::SavedState;
  void SaveState(SavedState* dest) const { harmonic_oscillator_.SaveState(dest); }
  void RestoreState(const SavedState& src) { harmonic_oscillator_.RestoreState(src); }
  
  virtual void Init(stmlib::BufferAllocator* allocator);
  virtual void Reset();
  virtual void LoadUserData(const uint8_t* user_data) { }
  virtual void Render(const EngineParameters& parameters,
      float* out,
      float* aux,
      size_t size,
      bool* already_enveloped);
 
 private:
  // Smooth both banks. Returns their sums, which normalize the results.
  static void Smooth(
      const float* amplitudes, const float* targets, float* next,
      float* main_sum, float* organ_sum);
  // Leave the held state.
  void Release();
  // Whether the normalized results leave every amplitude as it was.
  bool Settled(
      const float* amplitudes, const float* next, float main_scale,
      float organ_scale);

  HarmonicOscillator harmonic_oscillator_;

  // The amplitudes, their targets and the controls of these targets.
  float* amplitudes_;
  float last_note_;
  bool fixed_;
  bool held_;
  // The harmonics that moved last, in the main bank and in either bank.
  uint8_t moving_main_;
  uint8_t moving_;

  DISALLOW_COPY_AND_ASSIGN(AdditiveEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_ADDITIVE_ENGINE_H_
