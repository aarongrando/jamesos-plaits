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
#include "plaits/dsp/noise/random_blocks.h"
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
  svf_state_1_ = svf_state_2_ = 0.0f;
  dc_pole_ = 1.0f - 20.0f / kSampleRate;
  dc_x_ = 0.0f;
  dc_y_ = 0.0f;
  dispersion_noise_ = 0.0f;
  idle_blocks_ = idle_position_ = 0;
  curved_bridge_ = 0.0f;
  src_phase_ = 0.0f;
}

// Hoisting the shared controls changes how LLVM groups products and
// sums. Keep the target's rounded intermediates explicit, including the
// two pitch table factors that multiply each voice's own f0.
void String::Parameters::Update(float amount, float b, float damping) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
  float cutoff = min((b * 24.0f + 12.0f) + damping * damping * 60.0f, 84.0f);
#else
  float cutoff = min(12.0f + damping * damping * 60.0f + b * 24.0f, 84.0f);
#endif
  non_linearity = amount;
  brightness = b;
  // SemitonesToRatio, before the infinite-decay crossfade.
  float pitch = cutoff + 128.0f;
  MAKE_INTEGRAL_FRACTIONAL(pitch)
  pitch_high = lut_pitch_ratio_high[pitch_integral];
  pitch_low = lut_pitch_ratio_low[
      static_cast<int32_t>(pitch_fractional * 256.0f)];
  to_infinite = 0.0f;
  if (damping >= 0.95f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    to_infinite = damping * 20.0f - 19.0f;
#else
    to_infinite = 20.0f * (damping - 0.95f);
#endif
    b += to_infinite * (1.0f - b);
    cutoff += to_infinite * (128.0f - cutoff);
  }
  compensation = Interpolate(lut_svf_shift, cutoff, 1.0f);
  amount = __builtin_fabsf(amount);
  const float stretch = amount * (2.0f - amount);
  stretch_point = stretch * 0.225f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  stretch_factor = 0.408f - stretch * (0.225f * 0.308f);
  noise_filter = 0.06f + (b * b) * 0.94f;
#else
  stretch_factor = 0.408f - stretch_point * 0.308f;
  noise_filter = 0.06f + 0.94f * b * b;
#endif
  const float noise = amount > 0.75f ? 4.0f * (amount - 0.75f) : 0.0f;
  noise_amount = noise * noise * 0.1f;
  bridge_curving = amount * amount * 0.01f;
  ap_gain = -0.618f * amount / (0.15f + amount);
}

__attribute__((noinline)) void String::CatchUpNoise() {
  float dispersion_noise = dispersion_noise_;
  for (int i = idle_blocks_; i; --i) {
    const int j = idle_position_ - i;
    const IdleBlock& block = idle_[j < 0 ? j + kMaxIdleBlocks : j];
    uint32_t rng = block.rng;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (size_t n = 0; n < kBlockSize; ++n) {
      rng = rng * 1664525L + 1013904223L;
      const float noise = static_cast<float>(rng) / 4294967296.0f - 0.5f;
      ONE_POLE(dispersion_noise, noise, block.noise_filter)
    }
  }
  dispersion_noise_ = dispersion_noise;
  idle_blocks_ = 0;
}

template<StringNonLinearity non_linearity>
void String::ProcessInternal(
    float f0, const Parameters& p,
    const float* in, float* out, size_t size) {
  float delay = 1.0f / f0;
  delay = FiniteClamp(delay, 4.0f, kDelayLineSize - 4.0f);
  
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

  float damping_f;
  {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
    damping_f = FiniteMin(f0 * p.pitch_high * p.pitch_low, 0.499f);
#else
    damping_f = min(f0 * (p.pitch_high * p.pitch_low), 0.499f);
#endif
    damping_f += p.to_infinite * (0.4999f - damping_f);
  }

  const float damping_compensation = p.compensation;
  ParameterInterpolator delay_modulation(
      &delay_, delay * damping_compensation, size);
  const float stretch_point = p.stretch_point;
  const float noise_amount = p.noise_amount;
  const float noise_filter = p.noise_filter;
  const float ap_gain = p.ap_gain;
  const float bridge_curving = p.bridge_curving;
  float stretch_correction = (160.0f / kSampleRate) * delay;
  stretch_correction = FiniteClamp(stretch_correction, 1.0f, 2.1f);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  float stretch_offset = p.stretch_factor * stretch_correction;
  if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
    // Round the pitch correction once, before the moving tap product.
    __asm__("" : "+r"(stretch_offset));
  }
#endif

  // Each resonator step writes exactly one output into the line before
  // moving its cursor back. Its two newest entries are the SRC history.
  float* const line = string_.line();
  size_t write_ptr = string_.write_ptr();
  float out_1 = 0.0f, out_0 = 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // At full rate the target computes Crossfade(a, b, 1) as b.
  if (__builtin_expect(src_ratio != 1.0f, 0))
#endif
  {
    out_1 = string_.ReadInteger(2);
    out_0 = string_.ReadInteger(1);
  }

  // A freshly rotated pitch-history slot can be zero. No resonator step
  // occurs in this block, and the interpolated output is constant.
  if (src_ratio == 0.0f) {
    const float held = Crossfade(out_1, out_0, src_phase_);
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
  float curved_bridge = curved_bridge_;
  // A run of several blocks takes the draws that short calls would give this
  // string of three. The caller moves the generator on.
  const bool noise_idle = non_linearity == STRING_NON_LINEARITY_DISPERSION &&
      noise_amount == 0.0f && src_ratio == 1.0f && size % kBlockSize == 0;
  uint32_t rng = 0;
  if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
    rng = Random::state();
    if (noise_idle) {
      uint32_t block = rng;
      rng = SkipRandomBlock(rng);
      for (size_t i = 0; i < size; i += kBlockSize) {
        idle_[idle_position_].rng = block;
        idle_[idle_position_].noise_filter = noise_filter;
        if (++idle_position_ == kMaxIdleBlocks) idle_position_ = 0;
        if (idle_blocks_ < kMaxIdleBlocks) ++idle_blocks_;
        block = SkipThreeRandomBlocks(block);
      }
    } else if (idle_blocks_) {
      CatchUpNoise();
    }
  }
  float dispersion_noise = dispersion_noise_;
  float s1 = svf_state_1_;
  float s2 = svf_state_2_;
  float dc_x = dc_x_;
  float dc_y = dc_y_;
  const float dc_pole = dc_pole_;
  const float g = OnePole::tan<FREQUENCY_FAST>(damping_f);
  const float r = 2.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Match LLVM's relaxed-FP grouping of the fixed-Q Svf denominator.
  const float h = PositiveReciprocal(1.0f + (r + g) * g);
#else
  const float h = PositiveReciprocal(1.0f + r * g + g * g);
#endif
  float* const stretch_line = stretch_.line();
  size_t stretch_write_ptr = stretch_.write_ptr();
  typedef DelayLine<float, kDelayLineSize> StringLine;
  typedef DelayLine<float, kDelayLineSize / 4> StretchLine;
  auto step_noise = [&]() __attribute__((always_inline)) {
    rng = rng * 1664525L + 1013904223L;
    const float noise = static_cast<float>(rng) / 4294967296.0f - 0.5f;
    ONE_POLE(dispersion_noise, noise, noise_filter)
  };
  auto render = [&](bool full_rate, bool steady_stretch)
      __attribute__((always_inline)) {
    for (size_t n = 0; n < size; ++n) {
      if (!full_rate) src_phase += src_ratio;
      if (full_rate || src_phase > 1.0f) {
        if (!full_rate) src_phase -= 1.0f;

        float delay = delay_modulation.Next();
        float s = 0.0f;

        if (non_linearity == STRING_NON_LINEARITY_DISPERSION) {
          if (!steady_stretch && !noise_idle) {
            step_noise();
            delay *= 1.0f + dispersion_noise * noise_amount;
          }
          float ap_delay = delay * stretch_point;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          // Preserve the rounded tap before multiplying by the correction.
          __asm__("" : "+r"(ap_delay));
          const float main_delay = delay - ap_delay * stretch_offset;
#else
          const float main_delay = delay -
              ap_delay * p.stretch_factor * stretch_correction;
#endif
          // The allpass tap is at most 0.225 of the delay. With the
          // correction capped at 2.1, the main tap exceeds 0.80 of the
          // delay, so a valid allpass tap implies a valid main tap.
          if (steady_stretch || ap_delay >= 4.0f) {
            s = StringLine::ReadAt(line, write_ptr, main_delay);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
            // Round the interpolation before adding the allpass feedback.
            __asm__("" : "+r"(s));
#endif
            s = StretchLine::AllpassAt(
                stretch_line, stretch_write_ptr, s, ap_delay, ap_gain);
          } else {
            s = StringLine::ReadHermiteAt(line, write_ptr, delay);
          }
        } else {
          delay *= 1.0f - curved_bridge * bridge_curving;
          s = StringLine::ReadHermiteAt(line, write_ptr, delay);
          float value = __builtin_fabsf(s) - 0.025f;
          float sign = s > 0.0f ? 1.0f : -1.5f;
          curved_bridge = (__builtin_fabsf(value) + value) * sign;
        }

        s += in[n];
        if (__builtin_expect(__builtin_fabsf(s) > 20.0f, 0)) {
          s = __builtin_copysignf(20.0f, s);
        }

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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      out[n] += full_rate ? out_0 : Crossfade(out_1, out_0, src_phase);
#else
      out[n] += Crossfade(out_1, out_0, full_rate ? 1.0f : src_phase);
#endif
    }
  };
  if (src_ratio == 1.0f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // With no delay noise, the ramp is monotone. If the shortest allpass
    // tap exceeds four samples, the main tap also does (stretch <= 0.225,
    // correction <= 2.1). Leave 0.1 sample for rounding across the block.
    if (noise_idle &&
        min(delay_, delay * damping_compensation) * stretch_point > 4.1f) {
      if (__builtin_expect(delay_modulation.subsample(1.0f) == delay_, 0)) {
        // A rounded step of zero keeps every tap fixed. The shortest
        // main delay here exceeds 0.80 * 4.1 / 0.225 > 14 samples.
        // Read one block before writing the main line, but update the
        // shorter allpass line on every sample.
        static_assert(kBlockSize <= 14, "Block exceeds the shortest main delay");
        float wave[kBlockSize];
        float ap_delay = delay_ * stretch_point;
        __asm__("" : "+r"(ap_delay));
        const float main_delay = delay_ - ap_delay * stretch_offset;
        const size_t main_offset = static_cast<size_t>(main_delay);
        const float frac = main_delay - static_cast<float>(main_offset);
        const size_t ap_offset = static_cast<size_t>(ap_delay);
        for (size_t left = size; left; left -= kBlockSize) {
        size_t main_read = write_ptr + main_offset;
        float last = line[(main_read + 1) % kDelayLineSize];
        // When all three cursors stay inside their lines, use fixed
        // offsets for this block. Short allpass taps can feed back a
        // value written earlier in the block, so keep the writes in order.
        constexpr size_t kStretchSize = kDelayLineSize / 4;
        const size_t read = main_read % kDelayLineSize;
        const size_t ap_read = (stretch_write_ptr + ap_offset) % kStretchSize;
        if (__builtin_expect(read >= kBlockSize - 1 &&
            ap_read >= kBlockSize - 1 && stretch_write_ptr >= kBlockSize - 1, 1)) {
          const float* main = line + read;
          const float* tap = stretch_line + ap_read;
          float* write = stretch_line + stretch_write_ptr;
#pragma clang loop unroll(full)
          for (int i = 0; i < static_cast<int>(kBlockSize); ++i) {
            const float a = main[-i];
            float sample = a + (last - a) * frac;
            last = a;
            __asm__("" : "+r"(sample));
            const float feedback = tap[-i];
            const float value = sample + ap_gain * feedback;
            write[-i] = value;
            wave[i] = -value * ap_gain + feedback;
          }
          stretch_write_ptr = (stretch_write_ptr - kBlockSize) % kStretchSize;
        } else {
#pragma clang loop unroll(disable)
          for (size_t i = 0; i < kBlockSize; ++i) {
            float a = line[main_read-- % kDelayLineSize];
            float sample = a + (last - a) * frac;
            last = a;
            __asm__("" : "+r"(sample));
            wave[i] = StretchLine::AllpassAt(
                stretch_line, stretch_write_ptr, sample, ap_offset, ap_gain);
          }
        }
#pragma clang loop unroll_count(2)
        for (size_t i = 0; i < kBlockSize; ++i) {
          float s = wave[i] + in[i];
          if (__builtin_expect(__builtin_fabsf(s) > 20.0f, 0)) {
            s = __builtin_copysignf(20.0f, s);
          }
          const float old_x = dc_x;
          dc_x = s;
          s = dc_y = dc_y * dc_pole + dc_x - old_x;
          float hp = (s - r * s1 - g * s1 - s2) * h;
          float bp = g * hp + s1;
          s1 = g * hp + bp;
          float lp = g * bp + s2;
          s2 = g * bp + lp;
          line[write_ptr] = lp;
          write_ptr = StringLine::Previous(write_ptr);
          out[i] += lp;
        }
        in += kBlockSize;
        out += kBlockSize;
        }
      } else {
        render(true, true);
      }
    } else {
      render(true, false);
    }
#else
    render(true, false);
#endif
  } else {
    render(false, false);
  }
  src_phase_ = src_phase;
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

template void String::ProcessInternal<STRING_NON_LINEARITY_CURVED_BRIDGE>(
    float, const Parameters&, const float*, float*, size_t);
template void String::ProcessInternal<STRING_NON_LINEARITY_DISPERSION>(
    float, const Parameters&, const float*, float*, size_t);

}  // namespace plaits
