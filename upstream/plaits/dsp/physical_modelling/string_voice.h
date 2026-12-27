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

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/physical_modelling/string.h"

namespace plaits {

class StringVoice {
 public:
  StringVoice() { }
  ~StringVoice() { }
  
  void Init(float* line);
  void Reset(float* line);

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

  // The excitation filter, without the key that Svf keeps to reuse its
  // coefficients. Only a trigger changes them.
  struct FilterState {
    stmlib::Svf::History history;
    float g, r, h;
  };

  // What the original keeps across Reset(). A settled filter is detected
  // again by the next render, which gives the same samples.
  struct SavedState {
    FilterState filter;
    float delay;
    uint32_t remaining_noise_samples;
  };
  void SaveState(SavedState* dest) const;
  void RestoreState(const SavedState& src);

  // Writes the excitation to temp and adds it to aux.
  // The unpatched trigger (sustain) is unreachable here. See
  // plaits_config.h.
  // Returns true if it was held for the whole call, with temp unchanged.
  bool Excite(bool trigger, float f0, float brightness, float* temp,
              float* aux, size_t size);

  // Every string shares the knob-dependent coefficients and the scratch
  // buffer, which holds at least size samples. "line" is this string's own
  // delay memory.
  inline void Render(float f0, const String::Parameters& controls, bool held,
                     float* line, float* temp, float* out, size_t size) {
    string_.Process(line, f0, controls, held, constant_excitation_,
                    temp, out, size);
  }

 private:
  friend class StringEngine;

  inline bool excitation_held() const { return excitation_held_; }
  inline uint32_t noise_samples_left() const { return remaining_noise_samples_; }
  inline float excitation_sample() const { return constant_excitation_; }

  inline void Refresh() { string_.Refresh(); }

  inline void LoadFilter(stmlib::Svf* filter) const {
    filter->set_g_r_h(filter_.g, filter_.r, filter_.h);
    filter->set_history(filter_.history);
  }
  inline void StoreFilter(const stmlib::Svf& filter) {
    filter_.history = filter.history();
    filter_.g = filter.g();
    filter_.r = filter.r();
    filter_.h = filter.h();
  }

  FilterState filter_;
  String string_;
  uint32_t remaining_noise_samples_;
  float constant_excitation_;
  bool excitation_held_;
  
  DISALLOW_COPY_AND_ASSIGN(StringVoice);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_STRING_VOICE_H_
