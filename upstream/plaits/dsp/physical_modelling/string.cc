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

#include "plaits/dsp/physical_modelling/string.h"

#include <cmath>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/resources.h"

namespace plaits {
  
using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void String::Init(BufferAllocator* allocator) {
  string_.Init(allocator->Allocate<float>(kDelayLineSize));
  stretch_.Init(allocator->Allocate<float>(kDelayLineSize / 4));
  delay_ = 100.0f;
  Reset();
}

void String::Reset() {
  string_.Reset();
  stretch_.Reset();
  iir_damping_filter_.Init();
  svf_state_1_ = svf_state_2_ = 0.0f;
  dc_pole_ = 1.0f - 20.0f / kSampleRate;
  dc_x_ = 0.0f;
  dc_y_ = 0.0f;
  dispersion_noise_ = 0.0f;
  curved_bridge_ = 0.0f;
  out_sample_[0] = out_sample_[1] = 0.0f;
  src_phase_ = 0.0f;
}

void String::Process(
    float f0,
    float non_linearity_amount,
    float brightness,
    float damping,
    const float* in,
    float* out,
    size_t size) {
  if (non_linearity_amount <= 0.0f) {
    ProcessInternal<STRING_NON_LINEARITY_CURVED_BRIDGE>(
        f0, -non_linearity_amount, brightness, damping, in, out, size);
  } else {
    ProcessInternal<STRING_NON_LINEARITY_DISPERSION>(
        f0, non_linearity_amount, brightness, damping, in, out, size);
  }
}

template<StringNonLinearity non_linearity>
void String::ProcessInternal(
    float f0,
    float non_linearity_amount,
    float brightness,
    float damping,
    const float* in,
    float* out,
    size_t size) {
  float delay = 1.0f / f0;
  CONSTRAIN(delay, 4.0f, kDelayLineSize - 4.0f);
  
  // If there is not enough delay time in the delay line, we play at the
  // lowest possible note and we upsample on the fly with a shitty linear
  // interpolator. We don't care because it's a corner case (f0 < 11.7Hz)
  float src_ratio = delay * f0;
  if (src_ratio >= 0.9999f) {
    // When we are above 11.7 Hz, we make sure that the linear interpolator
    // does not get in the way.
    src_phase_ = 1.0f;
    src_ratio = 1.0f;
  }

  float damping_cutoff = min(
      12.0f + damping * damping * 60.0f + brightness * 24.0f,
      84.0f);
  float damping_f = min(f0 * SemitonesToRatio(damping_cutoff), 0.499f);
  
  // Crossfade to infinite decay.
  if (damping >= 0.95f) {
    float to_infinite = 20.0f * (damping - 0.95f);
    brightness += to_infinite * (1.0f - brightness);
    damping_f += to_infinite * (0.4999f - damping_f);
    damping_cutoff += to_infinite * (128.0f - damping_cutoff);
  }
  
  iir_damping_filter_.set_f_q<FREQUENCY_FAST>(damping_f, 0.5f);
  
  float damping_compensation = Interpolate(lut_svf_shift, damping_cutoff, 1.0f);
  
  // Linearly interpolate delay time.
  ParameterInterpolator delay_modulation(
      &delay_, delay * damping_compensation, size);
  
  float stretch_point = non_linearity_amount * (2.0f - non_linearity_amount) * 0.225f;
  float stretch_correction = (160.0f / kSampleRate) * delay;
  CONSTRAIN(stretch_correction, 1.0f, 2.1f);
  
  float noise_amount_sqrt = non_linearity_amount > 0.75f
      ? 4.0f * (non_linearity_amount - 0.75f)
      : 0.0f;
  float noise_amount = noise_amount_sqrt * noise_amount_sqrt * 0.1f;
  float noise_filter = 0.06f + 0.94f * brightness * brightness;
  
  float bridge_curving_sqrt = non_linearity_amount;
  float bridge_curving = bridge_curving_sqrt * bridge_curving_sqrt * 0.01f;
  
  float ap_gain = -0.618f * non_linearity_amount / (0.15f + __builtin_fabsf(non_linearity_amount));
  
  // A freshly rotated pitch-history slot can be zero. No resonator step
  // occurs in this block, and the interpolated output is constant.
  if (src_ratio == 0.0f) {
    const float held = Crossfade(out_sample_[1], out_sample_[0], src_phase_);
    while (size--) {
      *out++ += held;
    }
    return;
  }

  // The loop below keeps every piece of state in locals (written back after
  // the loop) with the same arithmetic as the member versions.
  // src_ratio == 1.0f only after the snap above, which also sets src_phase_
  // to exactly 1.0f; the full-rate crossfade factor is therefore 1.0f.
  float src_phase = src_phase_;
  float out_1 = out_sample_[1];
  float out_0 = out_sample_[0];
  float curved_bridge = curved_bridge_;
  float dispersion_noise = dispersion_noise_;
  float s1 = svf_state_1_;
  float s2 = svf_state_2_;
  float dc_x = dc_x_;
  float dc_y = dc_y_;
  const float dc_pole = dc_pole_;
  const float g = iir_damping_filter_.g();
  const float r = iir_damping_filter_.r();
  const float h = iir_damping_filter_.h();
  float* const line = string_.line();
  size_t write_ptr = string_.write_ptr();
  float* const stretch_line = stretch_.line();
  size_t stretch_write_ptr = stretch_.write_ptr();
  uint32_t rng = 0;
  if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
    rng = Random::state();
  }
  typedef DelayLine<float, kDelayLineSize> StringLine;
  typedef DelayLine<float, kDelayLineSize / 4> StretchLine;
  auto render = [&](bool full_rate) __attribute__((always_inline)) {
    for (size_t n = 0; n < size; ++n) {
      if (!full_rate) src_phase += src_ratio;
      if (full_rate || src_phase > 1.0f) {
        if (!full_rate) src_phase -= 1.0f;

        float delay = delay_modulation.Next();
        float s = 0.0f;

        if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
          rng = rng * 1664525L + 1013904223L;
          float noise = static_cast<float>(rng) / 4294967296.0f - 0.5f;
          ONE_POLE(dispersion_noise, noise, noise_filter)
          delay *= 1.0f + dispersion_noise * noise_amount;
        } else {
          delay *= 1.0f - curved_bridge * bridge_curving;
        }

        if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
          float ap_delay = delay * stretch_point;
          float main_delay = delay - ap_delay * (0.408f - stretch_point * 0.308f) * stretch_correction;
          if (ap_delay >= 4.0f && main_delay >= 4.0f) {
            s = StringLine::ReadAt(line, write_ptr, main_delay);
            s = StretchLine::AllpassAt(
                stretch_line, stretch_write_ptr, s, ap_delay, ap_gain);
          } else {
            s = StringLine::ReadHermiteAt(line, write_ptr, delay);
          }
        } else {
          s = StringLine::ReadHermiteAt(line, write_ptr, delay);
        }

        if (non_linearity == STRING_NON_LINEARITY_CURVED_BRIDGE) {
          float value = __builtin_fabsf(s) - 0.025f;
          float sign = s > 0.0f ? 1.0f : -1.5f;
          curved_bridge = (__builtin_fabsf(value) + value) * sign;
        }

        s += in[n];
        CONSTRAIN(s, -20.0f, +20.0f);

        {
          // DCBlocker::Process for one sample.
          float old_x = dc_x;
          dc_x = s;
          s = dc_y = dc_y * dc_pole + dc_x - old_x;
        }
        {
          // Svf::Process<FILTER_MODE_LOW_PASS>.
          float hp, bp, lp;
          hp = (s - r * s1 - g * s1 - s2) * h;
          bp = g * hp + s1;
          s1 = g * hp + bp;
          lp = g * bp + s2;
          s2 = g * bp + lp;
          s = lp;
        }
        line[write_ptr] = s;
        write_ptr = StringLine::Previous(write_ptr);

        out_1 = out_0;
        out_0 = s;
      }
      out[n] += Crossfade(out_1, out_0, full_rate ? 1.0f : src_phase);
    }
  };
  if (src_ratio == 1.0f) {
    render(true);
  } else {
    render(false);
  }
  src_phase_ = src_phase;
  out_sample_[1] = out_1;
  out_sample_[0] = out_0;
  curved_bridge_ = curved_bridge;
  dispersion_noise_ = dispersion_noise;
  svf_state_1_ = s1;
  svf_state_2_ = s2;
  dc_x_ = dc_x;
  dc_y_ = dc_y;
  string_.set_write_ptr(write_ptr);
  stretch_.set_write_ptr(stretch_write_ptr);
  if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
    Random::Seed(rng);
  }
}

}  // namespace plaits
