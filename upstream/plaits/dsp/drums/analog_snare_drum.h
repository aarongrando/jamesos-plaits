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
// 808 snare drum model, revisited.

#ifndef PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_
#define PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/noise/random_blocks.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class AnalogSnareDrum {
 public:
  AnalogSnareDrum() { }
  ~AnalogSnareDrum() { }

  static const int kNumModes = 5;

  PLAITS_COLD_INIT_ATTR void Init() {
    pulse_remaining_samples_ = 0;
    pulse_ = 0.0f;
    pulse_height_ = 0.0f;
    pulse_lp_ = 0.0f;
    noise_envelope_ = 0.0f;
    sustain_gain_ = 0.0f;
    filter_key_valid_ = false;
    decay_coefficients_cached_ = false;

    for (int i = 0; i < kNumModes; ++i) {
      resonator_[i].Init();
      oscillator_[i].Init();
    }
    noise_filter_.Init();
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size) {
    if (sustain) RenderImpl<true, false>(trigger, accent, f0, tone, decay, snappy, out, size, nullptr);
    else RenderImpl<false, false>(trigger, accent, f0, tone, decay, snappy, out, size, nullptr);
  }

  void Render(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float snappy, float* PLAITS_RENDER_OUT_RESTRICT out, size_t size,
      uint32_t* local_random_state) {
    if (sustain) RenderImpl<true, true>(trigger, accent, f0, tone, decay, snappy, out, size, local_random_state);
    else RenderImpl<false, true>(trigger, accent, f0, tone, decay, snappy, out, size, local_random_state);
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // One band-pass mode with its coefficients and history in registers.
  // The arithmetic is that of stmlib::Svf::Process.
  struct Mode {
    explicit Mode(const stmlib::Svf& f)
        : r(f.r()), negative_r(-f.r()), g(f.g()), h(f.h()),
          s1(f.history().s1), s2(f.history().s2) { }
    __attribute__((always_inline)) inline float Integrate(float hp) {
#pragma clang fp reassociate(off)
      const float d = g * (hp * h);
      const float bp = d + s1;
      s1 = d + bp;
      const float t = g * bp;
      s2 = t + (t + s2);
      return bp;
    }
    __attribute__((always_inline)) inline float Next(float x) {
#pragma clang fp reassociate(off)
      return Integrate(x - r * s1 - g * s1 - s2);
    }
    __attribute__((always_inline)) inline float Ring() {
#pragma clang fp reassociate(off)
      return Integrate(negative_r * s1 - g * s1 - s2);
    }
    void Save(stmlib::Svf* f) const { f->set_history({s1, s2}); }
    const float r, negative_r, g, h;
    float s1, s2;
  };

  // A mode without gain still rings, so that it returns with TONE.
  static __attribute__((noinline)) void RingMode(
      stmlib::Svf* filter, size_t size) {
    Mode mode(*filter);
    for (; size >= 12; size -= 12) {
#pragma clang loop unroll(full)
      for (int i = 0; i < 12; ++i) mode.Ring();
    }
    while (__builtin_expect(size != 0, 0)) {
      mode.Ring();
      --size;
    }
    mode.Save(filter);
  }

  // The same for a mode without gain while the pulse still drives it.
  static __attribute__((noinline)) void ExciteMode(
      stmlib::Svf* filter, const float* in, size_t size) {
    Mode mode(*filter);
    for (; size >= 2; size -= 2) {
      mode.Next(*in++);
      mode.Next(*in++);
    }
    if (size) mode.Next(*in);
    mode.Save(filter);
  }

  // Render a mode, over or on top of the output.
  template <bool add, bool excited>
  static __attribute__((noinline)) void RenderMode(
      stmlib::Svf* filter, const float* in, float* out, size_t size,
      float gain, float leak) {
    Mode mode(*filter);
    const auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      float value;
      if (excited) {
        const float x = *in++;
        value = gain * (mode.Next(x) + x * leak);
      } else {
        value = gain * mode.Ring();
      }
      *out = add ? *out + value : value;
      ++out;
    };
    const size_t unroll = excited ? 2 : 6;
    for (; size >= unroll; size -= unroll) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < unroll; ++i) step();
    }
    while (__builtin_expect(size != 0, 0)) {
      step();
      --size;
    }
    mode.Save(filter);
  }

  // The two lowest modes always sound. Once the pulse has settled, render
  // them together over the output.
  static __attribute__((noinline)) void RenderRingingPair(
      stmlib::Svf* filters, float* out, size_t size, const float* gains) {
    Mode a(filters[0]), b(filters[1]);
    const float gain_a = gains[0], gain_b = gains[1];
    const auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      const float value = gain_a * a.Ring();
      *out++ = value + gain_b * b.Ring();
    };
    for (; size >= 3; size -= 3) {
      step();
      step();
      step();
    }
    while (__builtin_expect(size != 0, 0)) {
      step();
      --size;
    }
    a.Save(&filters[0]);
    b.Save(&filters[1]);
  }

  // Clip the shell and add the snares.
  __attribute__((noinline)) uint32_t RenderNoise(
      uint32_t rng, float decay, float snappy, float* out, size_t size,
      bool in_blocks) {
#pragma clang fp reassociate(off)
    Mode band(noise_filter_);
    float envelope = noise_envelope_;
    float shell_gain = 1.0f - snappy;
    const uint32_t multiplier = 1664525u, increment = 1013904223u;
    // Doubling the rectified draw instead of the gain is exact. The
    // draw is zero or normal, and neither doubling can overflow.
    const float word_scale = 1.0f / 1073741824.0f, two = 2.0f, zero = 0.0f;
    const float nine = 9.0f, curve = 27.0f;
    // Fold the scale of the random words into the gain. That is exact
    // while the scaled gain stays normal through a whole run.
    const float scaled_snappy = snappy * word_scale;
    const bool loud = envelope > 1.0e-15f;
    const auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      // Both rails have the same threshold. Keep the in-range
      // path straight through the original soft-limit curve.
      const float value = *out;
      // The rounded square is above 9 for exactly the values beyond 3.
      const float square = value * value;
      const float shell = __builtin_expect(square > nine, 0)
          ? __builtin_copysignf(1.0f, value)
          : value * (curve + square) / (curve + nine * value * value);
      // Round the envelope update before applying the snare gain.
      envelope *= decay;
      rng = rng * multiplier + increment;
      const float word = static_cast<float>(rng);
      float y = shell * shell_gain;
      float noise = word * word_scale - two;
      // A draw from the lower half leaves only the filter tail.
      noise = FiniteMax(noise, zero);
      float gain = envelope * snappy;
      noise *= gain;
      float x = band.Next(noise);
      x += y;
      *out++ = x;
    };
    if (loud && size >= 4) {
      // The assembly loads these by offset, next to float operations.
      struct {
        uint32_t multiplier, increment;
        float shell_gain, center, zero, scaled_snappy, r, g, h, one;
        size_t groups, blocks;
        uint32_t skip_multiplier, skip_increment;
      } data = {
        1664525u, 1013904223u, shell_gain, 2147483648.0f, 0.0f,
        scaled_snappy, band.r, band.g, band.h, 1.0f,
        in_blocks ? kBlockSize / 4 : size >> 2,
        in_blocks ? size / kBlockSize : 1,
        in_blocks ? 2941245873u : 1u, in_blocks ? 3167820124u : 0u
      };
      register float* out_r __asm__("r6") = out;
      register void* constants __asm__("r7") = &data;
      register float envelope_r __asm__("r8") = envelope;
      register float decay_r __asm__("r9") = decay;
      register float s1 __asm__("r10") = band.s1;
      register float s2 __asm__("r11") = band.s2;
      register uint32_t rng_r __asm__("r12") = rng;
      register float nine_r __asm__("r13") = 9.0f;
      register float curve_r __asm__("r14") = 27.0f;
      // The steps of the function above, scaled, in groups of four. In
      // blocks, the draws of the synthetic snare are skipped after each. A
      // clipped shell enters the division as a signed one over one.
      __asm__ volatile(
            ".Lblock%=:\n"
            "r15 = [r7+40]\n"
            ".Lnext%=:\n"
            "r0 = [r6+0]\n"
            "r1 = r0 * r0 (f)\n"
            "r2 = r13 * r0 (f)\n"
            "r2 = r2 * r0 (f)\n"
            "r2 = r14 + r2 (f)\n"
            "r3 = r14 + r1 (f)\n"
            "r3 = r0 * r3 (f)\n"
            "iff (r1 > r13) goto .Lclip0%=\n"
            ".Lin0%=:\n"
            "r3 = r3 / r2 (f)\n"
            "r8 = r8 * r9 (f)\n"
            "r1 = [r7+0]\n"
            "r12 = r12 * r1\n"
            "r2 = [r7+4]\n"
            "r12 = r12 + r2\n"
            "r0 = utof(r12)\n"
            "r1 = [r7+12]\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+16]\n"
            "r0 = fmax(r0, r1)\n"
            "r1 = [r7+20]\n"
            "r1 = r8 * r1 (f)\n"
            "r0 = r0 * r1 (f)\n"
            "r4 = [r7+8]\n"
            "r3 = r3 * r4 (f)\n"
            "r1 = [r7+24]\n"
            "r1 = r1 * r10 (f)\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+28]\n"
            "r2 = r1 * r10 (f)\n"
            "r0 = r0 - r2 (f)\n"
            "r0 = r0 - r11 (f)\n"
            "r2 = [r7+32]\n"
            "r0 = r0 * r2 (f)\n"
            "r0 = r1 * r0 (f)\n"
            "r2 = r0 + r10 (f)\n"
            "r10 = r0 + r2 (f)\n"
            "r1 = r1 * r2 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r2 = r2 + r3 (f)\n"
            "[r6++=4] = r2\n"
            "r0 = [r6+0]\n"
            "r1 = r0 * r0 (f)\n"
            "r2 = r13 * r0 (f)\n"
            "r2 = r2 * r0 (f)\n"
            "r2 = r14 + r2 (f)\n"
            "r3 = r14 + r1 (f)\n"
            "r3 = r0 * r3 (f)\n"
            "iff (r1 > r13) goto .Lclip1%=\n"
            ".Lin1%=:\n"
            "r3 = r3 / r2 (f)\n"
            "r8 = r8 * r9 (f)\n"
            "r1 = [r7+0]\n"
            "r12 = r12 * r1\n"
            "r2 = [r7+4]\n"
            "r12 = r12 + r2\n"
            "r0 = utof(r12)\n"
            "r1 = [r7+12]\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+16]\n"
            "r0 = fmax(r0, r1)\n"
            "r1 = [r7+20]\n"
            "r1 = r8 * r1 (f)\n"
            "r0 = r0 * r1 (f)\n"
            "r4 = [r7+8]\n"
            "r3 = r3 * r4 (f)\n"
            "r1 = [r7+24]\n"
            "r1 = r1 * r10 (f)\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+28]\n"
            "r2 = r1 * r10 (f)\n"
            "r0 = r0 - r2 (f)\n"
            "r0 = r0 - r11 (f)\n"
            "r2 = [r7+32]\n"
            "r0 = r0 * r2 (f)\n"
            "r0 = r1 * r0 (f)\n"
            "r2 = r0 + r10 (f)\n"
            "r10 = r0 + r2 (f)\n"
            "r1 = r1 * r2 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r2 = r2 + r3 (f)\n"
            "[r6++=4] = r2\n"
            "r0 = [r6+0]\n"
            "r1 = r0 * r0 (f)\n"
            "r2 = r13 * r0 (f)\n"
            "r2 = r2 * r0 (f)\n"
            "r2 = r14 + r2 (f)\n"
            "r3 = r14 + r1 (f)\n"
            "r3 = r0 * r3 (f)\n"
            "iff (r1 > r13) goto .Lclip2%=\n"
            ".Lin2%=:\n"
            "r3 = r3 / r2 (f)\n"
            "r8 = r8 * r9 (f)\n"
            "r1 = [r7+0]\n"
            "r12 = r12 * r1\n"
            "r2 = [r7+4]\n"
            "r12 = r12 + r2\n"
            "r0 = utof(r12)\n"
            "r1 = [r7+12]\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+16]\n"
            "r0 = fmax(r0, r1)\n"
            "r1 = [r7+20]\n"
            "r1 = r8 * r1 (f)\n"
            "r0 = r0 * r1 (f)\n"
            "r4 = [r7+8]\n"
            "r3 = r3 * r4 (f)\n"
            "r1 = [r7+24]\n"
            "r1 = r1 * r10 (f)\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+28]\n"
            "r2 = r1 * r10 (f)\n"
            "r0 = r0 - r2 (f)\n"
            "r0 = r0 - r11 (f)\n"
            "r2 = [r7+32]\n"
            "r0 = r0 * r2 (f)\n"
            "r0 = r1 * r0 (f)\n"
            "r2 = r0 + r10 (f)\n"
            "r10 = r0 + r2 (f)\n"
            "r1 = r1 * r2 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r2 = r2 + r3 (f)\n"
            "[r6++=4] = r2\n"
            "r0 = [r6+0]\n"
            "r1 = r0 * r0 (f)\n"
            "r2 = r13 * r0 (f)\n"
            "r2 = r2 * r0 (f)\n"
            "r2 = r14 + r2 (f)\n"
            "r3 = r14 + r1 (f)\n"
            "r3 = r0 * r3 (f)\n"
            "iff (r1 > r13) goto .Lclip3%=\n"
            ".Lin3%=:\n"
            "r3 = r3 / r2 (f)\n"
            "r8 = r8 * r9 (f)\n"
            "r1 = [r7+0]\n"
            "r12 = r12 * r1\n"
            "r2 = [r7+4]\n"
            "r12 = r12 + r2\n"
            "r0 = utof(r12)\n"
            "r1 = [r7+12]\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+16]\n"
            "r0 = fmax(r0, r1)\n"
            "r1 = [r7+20]\n"
            "r1 = r8 * r1 (f)\n"
            "r0 = r0 * r1 (f)\n"
            "r4 = [r7+8]\n"
            "r3 = r3 * r4 (f)\n"
            "r1 = [r7+24]\n"
            "r1 = r1 * r10 (f)\n"
            "r0 = r0 - r1 (f)\n"
            "r1 = [r7+28]\n"
            "r2 = r1 * r10 (f)\n"
            "r0 = r0 - r2 (f)\n"
            "r0 = r0 - r11 (f)\n"
            "r2 = [r7+32]\n"
            "r0 = r0 * r2 (f)\n"
            "r0 = r1 * r0 (f)\n"
            "r2 = r0 + r10 (f)\n"
            "r10 = r0 + r2 (f)\n"
            "r1 = r1 * r2 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r11 = r1 + r11 (f)\n"
            "r2 = r2 + r3 (f)\n"
            "[r6++=4] = r2\n"
            "if (--r15 != 0) goto .Lnext%=\n"
            "r0 = [r7+44]\n"
            "r1 = [r7+48]\n"
            "r2 = [r7+52]\n"
            "r12 = r12 * r1\n"
            "r0 = r0 + -1\n"
            "[r7+44] = r0\n"
            "r12 = r12 + r2\n"
            "if (r0 != 0) goto .Lblock%=\n"
            "goto .Ldone%=\n"
            ".Lclip0%=:\n"
            "r2 = [r7+36]\n"
            "r3 = r0\n"
            "r3 <= insert(r2, p:0, l:31)\n"
            "if (r7 != 0) goto .Lin0%=\n"
            ".Lclip1%=:\n"
            "r2 = [r7+36]\n"
            "r3 = r0\n"
            "r3 <= insert(r2, p:0, l:31)\n"
            "if (r7 != 0) goto .Lin1%=\n"
            ".Lclip2%=:\n"
            "r2 = [r7+36]\n"
            "r3 = r0\n"
            "r3 <= insert(r2, p:0, l:31)\n"
            "if (r7 != 0) goto .Lin2%=\n"
            ".Lclip3%=:\n"
            "r2 = [r7+36]\n"
            "r3 = r0\n"
            "r3 <= insert(r2, p:0, l:31)\n"
            "if (r7 != 0) goto .Lin3%=\n"
            ".Ldone%=:\n"
          : "+r"(out_r), "+r"(envelope_r), "+r"(s1), "+r"(s2), "+r"(rng_r)
          : "r"(constants), "r"(decay_r), "r"(nine_r), "r"(curve_r)
          : "r0", "r1", "r2", "r3", "r4", "r15", "memory");
      out = out_r;
      envelope = envelope_r;
      band.s1 = s1;
      band.s2 = s2;
      rng = rng_r;
      size = in_blocks ? 0 : size & 3;
    }
    while (size) {
      size_t frames = in_blocks ? kBlockSize : size;
      size -= frames;
      while (__builtin_expect(frames != 0, 0)) {
        step();
        --frames;
      }
      // The other blocks are the synthetic snare's.
      if (in_blocks) rng = SkipRandomBlock(rng);
    }
    noise_envelope_ = envelope;
    band.Save(&noise_filter_);
    return rng;
  }
#endif

  template <bool sustain, bool local_random, bool keep_sustain = true>
  void RenderImpl(
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float snappy,
      float* PLAITS_RENDER_OUT_RESTRICT out,
      size_t size,
      uint32_t* local_random_state,
      bool in_blocks = false) {
    const float decay_xt = decay * (1.0f + decay * (decay - 1.0f));
    const int kTriggerPulseDuration = 1.0e-3f * kSampleRate;
    const float kPulseDecayTime = 0.1e-3f * kSampleRate;
    uint32_t decay_bits, previous_decay_bits = 0;
    __builtin_memcpy(&decay_bits, &decay, sizeof(decay_bits));
    if (decay_coefficients_cached_) {
      __builtin_memcpy(&previous_decay_bits, &cached_decay_, sizeof(previous_decay_bits));
    }
    const bool same_decay = decay_coefficients_cached_ &&
        decay == cached_decay_ && decay_bits == previous_decay_bits;
    if (!decay_coefficients_cached_ || cached_decay_ != decay ||
        cached_snappy_ != snappy) {
      cached_decay_ = decay;
      cached_snappy_ = snappy;
      cached_q_ratio_ = stmlib::SemitonesToRatio(decay_xt * 84.0f);
      cached_noise_decay_ratio_ = stmlib::SemitonesToRatio(
          -decay * (50.0f + snappy * 10.0f));
      decay_coefficients_cached_ = true;
    }
    const float q = 2000.0f * cached_q_ratio_;
    const float noise_decay_ratio = cached_noise_decay_ratio_;
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
    const float noise_envelope_decay = 1.0f - 0.00234205924f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100 || PLAITS_ORIGINAL_CLOCK
    /* Reference rate: the official Mutable Instruments constant. */
    const float noise_envelope_decay = 1.0f - 0.0017f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
    const float noise_envelope_decay = 1.0f - 0.0015619829f *
        noise_decay_ratio;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
    const float noise_envelope_decay = 1.0f - 0.0019520973f *
        noise_decay_ratio;
#else
#error "Snare noise decay has no rate calibration for this source rate"
#endif
    float exciter_leak;
    {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      exciter_leak = snappy * (2.0f - snappy) * 0.1f;
    }
    
    snappy = snappy * 1.1f - 0.05f;
    snappy = FiniteClamp(snappy, 0.0f, 1.0f);
    
    if (trigger) {
      pulse_remaining_samples_ = kTriggerPulseDuration;
      pulse_height_ = 3.0f + 7.0f * accent;
      noise_envelope_ = 2.0f;
    }
    
    static const float kModeFrequencies[kNumModes] = {
        1.00f,
        2.00f,
        3.18f,
        4.16f,
        5.62f};
    
    float f[kNumModes];
    float gain[kNumModes];
    
    // These private filters all use the same block key. Check it once
    // and bypass the individual caches when refreshing coefficients.
    uint32_t f0_bits;
    __builtin_memcpy(&f0_bits, &f0, sizeof(f0_bits));
    const bool filters_changed = !filter_key_valid_ ||
        filter_f0_bits_ != f0_bits || !same_decay;
    if (sustain || filters_changed) {
      // Share the coefficient calculation across modes on a cache miss.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
      for (int i = 0; i < kNumModes; ++i) {
        f[i] = FiniteMin(f0 * kModeFrequencies[i], 0.499f);
        if (filters_changed) {
          resonator_[i].set_f_q_uncached<stmlib::FREQUENCY_FAST>(
              f[i],
              1.0f + f[i] * (i == 0 ? q : q * 0.25f));
        }
      }
    }

    if (tone < 0.666667f) {
      // 808-style (2 modes)
      tone *= 1.5f;
      gain[0] = 1.5f + (1.0f - tone) * (1.0f - tone) * 4.5f;
      gain[1] = 2.0f * tone + 0.15f;
      std::fill(&gain[2], &gain[kNumModes], 0.0f);
    } else {
      // What the 808 could have been if there were extra modes!
      tone = (tone - 0.666667f) * 3.0f;
      gain[0] = 1.5f - tone * 0.5f;
      gain[1] = 2.15f - tone * 0.7f;
      for (int i = 2; i < kNumModes; ++i) {
        gain[i] = tone;
        tone *= tone;
      }
    }

    if (filters_changed) {
      float f_noise = f0 * 16.0f;
      CONSTRAIN(f_noise, 0.0f, 0.499f);
      noise_filter_.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
          f_noise, 1.0f + f_noise * 1.5f);
      filter_f0_bits_ = f0_bits;
      filter_key_valid_ = true;
    }
        
    
    stmlib::ParameterInterpolator sustain_gain(
        &sustain_gain_,
        accent * decay,
        size);
    
    const auto next_pulse = [&]() {
      // Q45 / Q46
      float pulse = 0.0f;
      if (pulse_remaining_samples_) {
        --pulse_remaining_samples_;
        pulse = pulse_remaining_samples_ ? pulse_height_ : pulse_height_ - 1.0f;
        pulse_ = pulse;
      } else {
        pulse_ *= 1.0f - 1.0f / kPulseDecayTime;
        pulse = pulse_;
      }

      // R189 / C57 / R190 + C58 / C59 / R197 / R196 / IC14
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
      ONE_POLE(pulse_lp_, pulse, 0.85199170f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100 || PLAITS_ORIGINAL_CLOCK
      /* Reference rate: the official Mutable Instruments constant. */
      ONE_POLE(pulse_lp_, pulse, 0.75f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
      ONE_POLE(pulse_lp_, pulse, 0.72019377f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
      ONE_POLE(pulse_lp_, pulse, 0.79649657f);
#else
#error "Snare pulse low-pass has no rate calibration for this source rate"
#endif
      return pulse;
    };
    const auto next_noise = [&](float& envelope, float sustain_gain_value) {
      // C56 / R194 / Q48 / C54 / R188 / D54
      float noise = 2.0f * KitRandomFloat<local_random>(local_random_state) - 1.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // The random sample is finite. Its sign bit selects the silent
      // half of the rectifier without another floating-point comparison.
      int32_t bits;
      __builtin_memcpy(&bits, &noise, sizeof(bits));
      if (bits < 0) bits = 0;
      __builtin_memcpy(&noise, &bits, sizeof(bits));
#else
      if (noise < 0.0f) noise = 0.0f;
#endif
      envelope *= noise_envelope_decay;
      noise *= (sustain ? sustain_gain_value : envelope) * snappy * 2.0f;
      return noise;
    };
    const auto mix = [&](float shell, float sustain_gain_value) {
      shell = stmlib::SoftClip(shell);
      float noise = next_noise(noise_envelope_, sustain_gain_value);
      // C66 / R201 / C67 / R202 / R203 / Q49
      noise = noise_filter_.Process<stmlib::FILTER_MODE_BAND_PASS>(noise);
      
      // IC13
      *out++ = noise + shell * (1.0f - snappy);
    };

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Process one resonator at a time. The four upper modes share a
    // pulse train. Accumulate in the original mode order before clipping.
    if (!sustain) {
      while (size) {
        // Bound the excitation scratch on the audio thread's stack.
        constexpr size_t kExcitationSize = 4 * kBlockSize;
        static_assert(kExcitationSize == 48, "snare excitation scratch");
        float excitation[kExcitationSize];
        // With no pulse pending, equal pulse and low-pass states stay
        // equal once the pulse decay itself has reached a fixed point.
        // If the larger 0.026 drive rounds to zero, so does 0.006.
        // All five modes still ring, even when their gain is zero.
        const bool settled = !pulse_remaining_samples_ && pulse_ == pulse_lp_ &&
            pulse_ * (1.0f - 1.0f / kPulseDecayTime) == pulse_ &&
            0.026f * pulse_ == 0.0f;
        // A settled pulse needs no excitation scratch. Let the resonators
        // ring for the entire remaining run without saving between chunks.
        const size_t n = settled ? size : std::min(size, kExcitationSize);
        if (!settled) {
#pragma clang fp reassociate(off)
          for (size_t j = 0; j < n; ++j) {
            const float pulse = next_pulse();
            if (keep_sustain) sustain_gain.Next();
            out[j] = (pulse - pulse_lp_) + 0.006f * pulse;
            excitation[j] = 0.026f * pulse;
          }
          RenderMode<false, true>(
              &resonator_[0], out, out, n, gain[0], exciter_leak);
#pragma clang loop unroll(disable)
          for (int i = 1; i < kNumModes; ++i) {
            if (gain[i] == 0.0f) {
              ExciteMode(&resonator_[i], excitation, n);
            } else {
              RenderMode<true, true>(
                  &resonator_[i], excitation, out, n, gain[i], exciter_leak);
            }
          }
        } else {
          if (keep_sustain) {
            for (size_t j = 0; j < n; ++j) sustain_gain.Next();
          }
          RenderRingingPair(resonator_, out, n, gain);
#pragma clang loop unroll(disable)
          for (int i = 2; i < kNumModes; ++i) {
            if (gain[i] == 0.0f) {
              RingMode(&resonator_[i], n);
            } else {
              RenderMode<true, false>(
                  &resonator_[i], nullptr, out, n, gain[i], 0.0f);
            }
          }
        }
        if (local_random) {
          *local_random_state = RenderNoise(
              *local_random_state, noise_envelope_decay, snappy, out, n,
              in_blocks);
          out += n;
        } else {
          for (size_t j = 0; j < n; ++j) {
            const float shell = stmlib::SoftClip(*out);
            const float noise =
                noise_filter_.Process<stmlib::FILTER_MODE_BAND_PASS>(
                    next_noise(noise_envelope_, 0.0f));
            *out++ = noise + shell * (1.0f - snappy);
          }
        }
        size -= n;
      }
      return;
    }
#endif
    while (size--) {
      const float pulse = next_pulse();
      const float sustain_gain_value = sustain_gain.Next();
      float shell = 0.0f;
      for (int i = 0; i < kNumModes; ++i) {
        float excitation = i == 0
            ? (pulse - pulse_lp_) + 0.006f * pulse
            : 0.026f * pulse;
        shell += gain[i] * (sustain
            ? oscillator_[i].Next(f[i]) * sustain_gain_value * 0.25f
            : resonator_[i].Process<stmlib::FILTER_MODE_BAND_PASS>(
                  excitation) + excitation * exciter_leak);
      }
      mix(shell, sustain_gain_value);
      if (in_blocks && size % kBlockSize == 0) {
        *local_random_state = SkipRandomBlock(*local_random_state);
      }
    }
  }

  // What a snare carries from one render to the next. The coefficients are
  // recomputed by the next render, and the sustain state is never used.
  struct SavedState {
    int32_t pulse_remaining_samples;
    float pulse;
    float pulse_height;
    float pulse_lp;
    float noise_envelope;
    stmlib::Svf::History resonator[kNumModes];
    stmlib::Svf::History noise_filter;
  };

  void SaveState(SavedState* dest) const {
    dest->pulse_remaining_samples = pulse_remaining_samples_;
    dest->pulse = pulse_;
    dest->pulse_height = pulse_height_;
    dest->pulse_lp = pulse_lp_;
    dest->noise_envelope = noise_envelope_;
    for (int i = 0; i < kNumModes; ++i) {
      dest->resonator[i] = resonator_[i].history();
    }
    dest->noise_filter = noise_filter_.history();
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    pulse_remaining_samples_ = src.pulse_remaining_samples;
    pulse_ = src.pulse;
    pulse_height_ = src.pulse_height;
    pulse_lp_ = src.pulse_lp;
    noise_envelope_ = src.noise_envelope;
    for (int i = 0; i < kNumModes; ++i) {
      resonator_[i].set_history(src.resonator[i]);
    }
    noise_filter_.set_history(src.noise_filter);
  }

 private:
  int pulse_remaining_samples_;
  float pulse_;
  float pulse_height_;
  float pulse_lp_;
  float noise_envelope_;
  float sustain_gain_;
  uint32_t filter_f0_bits_;
  float cached_decay_;
  float cached_snappy_;
  float cached_q_ratio_;
  float cached_noise_decay_ratio_;
  bool decay_coefficients_cached_;
  bool filter_key_valid_;
  
  stmlib::Svf resonator_[kNumModes];
  stmlib::Svf noise_filter_;

  // Replace the resonators in "free running" (sustain) mode.
  SineOscillator oscillator_[kNumModes];
  
  DISALLOW_COPY_AND_ASSIGN(AnalogSnareDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_ANALOG_SNARE_DRUM_H_
