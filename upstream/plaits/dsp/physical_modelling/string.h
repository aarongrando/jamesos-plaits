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
// Comb filter / KS string. "Lite" version of the implementation used in Rings.

#ifndef PLAITS_DSP_PHYSICAL_MODELLING_STRING_H_
#define PLAITS_DSP_PHYSICAL_MODELLING_STRING_H_

#include <algorithm>

#include "stmlib/stmlib.h"

#include "stmlib/dsp/filter.h"
#include "stmlib/utils/buffer_allocator.h"

#include "plaits/dsp/physical_modelling/delay_line.h"

namespace plaits {

const size_t kDelayLineSize = 1024;

enum StringNonLinearity {
  STRING_NON_LINEARITY_CURVED_BRIDGE,
  STRING_NON_LINEARITY_DISPERSION
};

class String {
 public:
  String() { }
  ~String() { }
  
  // Pitch-independent part of the per-block resonator setup.
  struct Parameters {
    Parameters(float amount, float brightness, float damping);

    float non_linearity;
    float brightness;
    float pitch_high, pitch_low;
    float to_infinite;
    float compensation;
    float stretch_point, stretch_factor;
    float noise_amount, noise_filter;
    float ap_gain, bridge_curving;
  };

  void Init(stmlib::BufferAllocator* allocator);
  void Reset();
  void Process(
      float f0,
      float non_linearity_amount,
      float brightness,
      float damping,
      const float* in,
      float* out,
      size_t size) {
    Process(f0, Parameters(non_linearity_amount, brightness, damping),
            in, out, size);
  }
  void Process(
      float f0, const Parameters& p,
      const float* in, float* out, size_t size) {
    if (p.non_linearity <= 0.0f) {
      ProcessInternal<STRING_NON_LINEARITY_CURVED_BRIDGE>(
          f0, p, in, out, size);
    } else {
      ProcessInternal<STRING_NON_LINEARITY_DISPERSION>(
          f0, p, in, out, size);
    }
  }

 private:
  template<StringNonLinearity non_linearity>
  void ProcessInternal(
      float f0, const Parameters& p,
      const float* in, float* out, size_t size);

  DelayLine<float, kDelayLineSize> string_;
  DelayLine<float, kDelayLineSize / 4> stretch_;
  
  // Coefficients come from the Svf; its state and the DC blocker's are kept
  // here so the render loop can hold them in registers.
  stmlib::Svf iir_damping_filter_;
  float svf_state_1_;
  float svf_state_2_;
  float dc_pole_;
  float dc_x_;
  float dc_y_;
  
  float delay_;
  float dispersion_noise_;
  float curved_bridge_;
  
  // Very crappy linear interpolation upsampler used for low pitches that
  // do not fit the delay line. Rarely used.
  float src_phase_;

  DISALLOW_COPY_AND_ASSIGN(String);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_MODELLING_STRING_H_
