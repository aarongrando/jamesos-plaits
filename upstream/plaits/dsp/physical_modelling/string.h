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

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/physical_modelling/delay_line.h"

namespace plaits {

const size_t kDelayLineSize = 1024;

class String {
 public:
  String() { }
  ~String() { }
  
  // Lower pitches do not fit the delay line and run at a reduced rate.
  static inline bool FullRate(float f0) {
    return f0 * (kDelayLineSize - 4.0f) > 1.0f;
  }

  // Pitch-independent part of the per-block resonator setup.
  struct Parameters {
    Parameters() { }
    Parameters(float amount, float brightness, float damping) {
      Update(amount, brightness, damping);
    }
    void Update(float amount, float brightness, float damping);

    float non_linearity;
    float brightness;
    float damping_ratio;
    float to_infinite;
    float compensation;
    float stretch_point, stretch_factor;
    float noise_amount, noise_filter;
    float ap_gain, bridge_curving;
  };

  // The caller owns the delay memory and passes the same kLineSize samples
  // to every call: the main line, then the stretching allpass line.
  static const size_t kStretchLineSize = kDelayLineSize / 4;
  static const size_t kLineSize = kDelayLineSize + kStretchLineSize;

  void Init(float* line);
  void Reset(float* line);

  // The interpolated delay is the only state that Reset() keeps.
  inline float delay() const { return delay_; }
  inline void set_delay(float delay) {
    delay_ = delay;
    Refresh();
  }

  // Adds size samples to out. "x" holds the excitation and is overwritten.
  // With held set, every excitation sample is "excitation" instead and the
  // previous contents of x are ignored.
  void Process(
      float* line, float f0, const Parameters& p, bool held, float excitation,
      float* x, float* out, size_t size);

  // Call after changing the pitch or the shared parameters, and before a
  // call that is not a multiple of kBlockSize samples long.
  inline void Refresh() { still_from_ = kNever; }

 private:
  static const uint8_t kNever = 255;

  struct Run {
    float* line;
    size_t position;
    float step;
    float src_ratio, target, stretch_correction;
    uint32_t bits;
    bool quiet;  // the caller adds the excitation
    bool noise_idle;
    float taps[kStringRunSize];  // before their excitation is added
  };

  __attribute__((noinline)) void Prepare(
      float f0, const Parameters& p, Run* run);
  __attribute__((noinline)) static uint32_t AddExcitation(
      const float* taps, float* x, size_t size);
  __attribute__((noinline)) uint32_t ReadWrappedTaps(
      float gain, const Run* run, float* x);
  __attribute__((noinline)) size_t ReadTapsSingly(
      const Parameters& p, Run* run, float* x, size_t size);
  __attribute__((noinline)) size_t ReadTaps(
      const Parameters& p, Run* run, float* wave, size_t size);
  __attribute__((noinline)) void Filter(
      float* line, const float* x, float* out, size_t size);
  __attribute__((noinline)) void ProcessSingle(
      const Parameters& p, Run* run, float excitation, float* x, float* out,
      size_t size);

  typedef DelayLine<float, kDelayLineSize> StringLine;
  typedef DelayLine<float, kStretchLineSize> StretchLine;

  uint16_t string_write_ptr_;
  uint16_t stretch_write_ptr_;

  // Keep only the delay elements. The fixed-Q filter coefficients
  // are local to each block.
  float svf_state_1_;
  float svf_state_2_;
  float dc_x_;
  float dc_y_;
  
  float delay_;
  float dispersion_noise_;
  float curved_bridge_;
  
  // Very crappy linear interpolation upsampler used for low pitches that
  // do not fit the delay line. Rarely used.
  float src_phase_;

  float g_, h_;

  // From still_from_ samples on, the interpolated delay no longer moves and
  // these offsets and both coefficients above hold until Refresh().
  float main_fraction_;
  uint16_t main_offset_;
  uint8_t ap_offset_;
  uint8_t still_from_;

  DISALLOW_COPY_AND_ASSIGN(String);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_MODELLING_STRING_H_
