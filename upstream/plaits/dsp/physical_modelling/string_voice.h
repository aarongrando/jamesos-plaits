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
// Extended Karplus-Strong, with all the niceties from Rings.

#ifndef PLAITS_DSP_PHYSICAL_STRING_VOICE_H_
#define PLAITS_DSP_PHYSICAL_STRING_VOICE_H_

#include "stmlib/dsp/filter.h"
#include "stmlib/utils/buffer_allocator.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/physical_modelling/string.h"

namespace plaits {

class StringVoice {
 public:
  StringVoice() { }
  ~StringVoice() { }
  
  void Init(stmlib::BufferAllocator* allocator);
  void Reset();

  // Every voice sees the same accent and knob settings for the block.
  struct Controls {
    __attribute__((always_inline))
    Controls(float accent, float structure, float b, float d) {
      brightness = b + 0.25f * accent * (1.0f - b);
      damping = d + 0.25f * accent * (1.0f - d);
      non_linearity = structure < 0.24f
          ? (structure - 0.24f) * 4.166f
          : (structure > 0.26f ? (structure - 0.26f) * 1.35135f : 0.0f);
    }
    float brightness, damping, non_linearity;
  };

  void RenderTriggered(
      bool trigger, float f0, const Controls& controls,
      float* temp, float* out, float* aux, size_t size) {
    RenderPrepared(trigger, f0, String::Parameters(
        controls.non_linearity, controls.brightness, controls.damping),
        temp, out, aux, size);
  }

  // Share the knob-dependent coefficients across the rotating strings.
  void RenderPrepared(
      bool trigger, float f0, const String::Parameters& controls,
      float* temp, float* out, float* aux, size_t size);

  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float structure,
      float brightness,
      float damping,
      float* temp,
      float* out,
      float* aux,
      size_t size) {
    // Unpatched trigger (sustain) is unreachable here. See plaits_config.h.
    (void)sustain;
    RenderTriggered(trigger, f0, Controls(accent, structure, brightness, damping),
                    temp, out, aux, size);
  }
  
 private:
  friend class StringEngine;

  // RenderHeld is used after checking this filter and ruling out a trigger.
  // Only the excitation is held. Run the string and its RNG as usual.
  inline bool excitation_held() const { return excitation_held_; }
  inline size_t noise_samples_left() const { return remaining_noise_samples_; }
  inline float excitation_sample() const { return constant_excitation_; }

  inline void RenderHeld(float f0, const String::Parameters& controls,
                         float* out, size_t size) {
    string_.Process(f0, controls, held_input_, out, size);
  }

  stmlib::Svf excitation_filter_;
  String string_;
  size_t remaining_noise_samples_;
  float constant_excitation_;
  bool excitation_held_;
  // Stored inside Voice's engine union. No extra arena allocation.
  float held_input_[kStringRunSize];
  
  DISALLOW_COPY_AND_ASSIGN(StringVoice);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_STRING_VOICE_H_
