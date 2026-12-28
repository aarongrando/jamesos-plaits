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
// Naive bass drum model (modulated oscillator with FM + envelope).
// Inadvertently 909-ish.

#ifndef PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_
#define PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

class SyntheticBassDrum;

class SyntheticBassDrumClick {
 public:
  SyntheticBassDrumClick() { }
  ~SyntheticBassDrumClick() { }
  
  void Init() {
    lp_ = 0.0f;
    hp_ = 0.0f;
    state_1_ = 0.0f;
    state_2_ = 0.0f;
    filter_.Init();
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(5000.0f / kSampleRate, 2.0f);
  }

  // Svf low-pass step with the coefficients of filter_ and the state kept
  // here (same arithmetic as stmlib::Svf::Process<FILTER_MODE_LOW_PASS>).
  inline float FilterLowPass(float in) {
    const float g = filter_.g();
    const float r = filter_.r();
    const float h = filter_.h();
    float hp, bp, lp;
    hp = (in - r * state_1_ - g * state_1_ - state_2_) * h;
    bp = g * hp + state_1_;
    state_1_ = g * hp + bp;
    lp = g * bp + state_2_;
    state_2_ = g * bp + lp;
    return lp;
  }

  void SetRate2() {
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(10000.0f / kSampleRate, 2.0f);
  }

  void SetFullRate() {
    filter_.set_f_q<stmlib::FREQUENCY_FAST>(5000.0f / kSampleRate, 2.0f);
  }
  
  float Process(float in) {
    SLOPE(lp_, in, 0.5f, 0.1f);
    ONE_POLE(hp_, lp_, 0.04f);
    return FilterLowPass(lp_ - hp_);
  }

  float ProcessRate2(float in) {
    SLOPE(lp_, in, 0.75f, 0.19f);
    ONE_POLE(hp_, lp_, 0.0784f);
    return FilterLowPass(lp_ - hp_);
  }
  
 private:
  friend class SyntheticBassDrum;
  float lp_;
  float hp_;
  float state_1_;
  float state_2_;
  stmlib::Svf filter_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrumClick);
};

class SyntheticBassDrumAttackNoise {
 public:
  SyntheticBassDrumAttackNoise() { }
  ~SyntheticBassDrumAttackNoise() { }
  
  void Init() {
    lp_ = 0.0f;
    hp_ = 0.0f;
  }
  
  template <bool local_random>
  float Render(uint32_t* local_random_state) {
    float sample = KitRandomFloat<local_random>(local_random_state);
    ONE_POLE(lp_, sample, 0.05f);
    ONE_POLE(hp_, lp_, 0.005f);
    return lp_ - hp_;
  }

  template <bool local_random>
  float RenderRate2(uint32_t* local_random_state) {
    const float sample = 0.5f * (
        KitRandomFloat<local_random>(local_random_state) +
        KitRandomFloat<local_random>(local_random_state));
    ONE_POLE(lp_, sample, 0.0975f);
    ONE_POLE(hp_, lp_, 0.009975f);
    return lp_ - hp_;
  }
  
 private:
  friend class SyntheticBassDrum;
  float lp_;
  float hp_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrumAttackNoise);
};

class SyntheticBassDrum {
 public:
  // The model storage is shared with other engines. Clear the transient
  // at construction, preserving the existing tail across an AUX resume.
  SyntheticBassDrum() : transient_env_(0.0f), transient_env_lp_(0.0f) { }
  ~SyntheticBassDrum() { }

  PLAITS_COLD_INIT_ATTR void Init() {
    phase_ = 0.0f;
    phase_noise_ = 0.0f;
    f0_ = 0.0f;
    fm_ = 0.0f;
    fm_lp_ = 0.0f;
    body_env_lp_ = 0.0f;
    body_env_ = 0.0f;
    body_env_pulse_width_ = 0;
    fm_pulse_width_ = 0;
    tone_lp_ = 0.0f;
    sustain_gain_ = 0.0f;
    rate2_previous_output_ = 0.0f;
    coefficient_cache_valid_ = false;
    
    click_.Init();
    noise_.Init();
  }

  // Group blocks only when the next stock pitch step rounds away.
  // A longer ramp then stays at exactly the same frequency, too.
  bool at_pitch(float f0) const {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    return f0_ + (f0 - f0_) / static_cast<float>(kBlockSize) == f0_;
  }

  void SetFullRateFilter() { click_.SetFullRate(); }
  void SetRate2PreviousOutput(float value) { rate2_previous_output_ = value; }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Click and attack noise, scaled by their envelope. They depend on neither
  // the oscillator nor the output filter, so R3 renders them into the output
  // first. Returns the random state after the block.
  template <bool rate2>
  __attribute__((noinline)) uint32_t RenderTransient(
      uint32_t rng, float level, float* wet, size_t size) {
#pragma clang fp reassociate(off)
    const int width_step = rate2 ? 2 : 1;
    const int stride = rate2 ? 2 : 1;
    // Both rates use the host's filter and mix order, each with its
    // own fixed click coefficients.
    stmlib::Svf click_filter;
    click_filter.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
        (rate2 ? 10000.0f : 5000.0f) / kSampleRate, 2.0f);
    float g = click_filter.g();
    float r = click_filter.r(), h = click_filter.h();
    const float base_decay = 1.0f - 1.0f / (0.005f * kSampleRate);
    float decay = rate2 ? base_decay * base_decay : base_decay;
    float env_f = rate2 ? 0.19f : 0.1f;
    float lp_f = rate2 ? 0.0975f : 0.05f;
    float hp_f = rate2 ? 0.009975f : 0.005f;
    float word_scale = (rate2 ? 0.5f : 1.0f) / 4294967296.0f;
    uint32_t multiplier = 1664525u * 1664525u;
    uint32_t increment = 1013904223u * (1664525u + 1u);
    float one = 1.0f;
    KeepValue(env_f, h, word_scale, hp_f, multiplier, g, one, r, increment,
        lp_f, decay);

    // Click and transient use the same pulse as the body, which steps the
    // stored width later.
    int width = body_env_pulse_width_;
    float env = transient_env_;
    float env_lp = transient_env_lp_;
    float click_lp = click_.lp_;
    float click_hp = click_.hp_;
    float s1 = click_.state_1_;
    float s2 = click_.state_2_;
    float noise_lp = noise_.lp_;
    float noise_hp = noise_.hp_;
    // With a constant input the click filter comes to rest. It then only
    // offsets the noise. That sum is held in units of the random words.
    float rest = 0.0f, rest_level = 0.0f;
    const auto quiet = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      rng = rng * multiplier + increment;
      float n = static_cast<float>(rng);
      n -= noise_lp;
      n *= lp_f;
      noise_lp += n;
      float m = noise_lp - noise_hp;
      m *= hp_f;
      noise_hp += m;
      env *= decay;
      float e = env - env_lp;
      e *= env_f;
      env_lp += e;
      float y = noise_lp - noise_hp;
      y += rest;
      y *= env_lp;
      y *= rest_level;
      *wet++ = y;
    };
    const auto step = [&](bool settled) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      if (!settled) {
        // The click uses the width after decrement. Its input rises
        // to one on the last held sample, before envelope decay starts.
        if (width > width_step) {
          click_lp += (0.0f - click_lp) * (rate2 ? 0.19f : 0.1f);
        } else {
          click_lp += (1.0f - click_lp) * (rate2 ? 0.75f : 0.5f);
        }
        ONE_POLE(click_hp, click_lp, (rate2 ? 0.0784f : 0.04f));
      }
      const float pulse = settled ? one : click_lp;
      const float d = g * (((pulse - click_hp) - r * s1 - g * s1 - s2) * h);
      const float bp = d + s1;
      s1 = d + bp;
      const float click_out = g * bp + s2;
      s2 = g * bp + click_out;
      rng = rng * multiplier + increment;
      float sample;
      if (rate2) {
        const float a = static_cast<float>(KitRandomWord(&rng));
        const float b = static_cast<float>(KitRandomWord(&rng));
        sample = (a + b) * word_scale;
      } else {
        sample = static_cast<float>(rng) * word_scale;
      }
      ONE_POLE(noise_lp, sample, lp_f);
      ONE_POLE(noise_hp, noise_lp, hp_f);
      if (!settled && width) {
        width = std::max(0, width - width_step);
      } else {
        env *= decay;
      }
      ONE_POLE(env_lp, env, env_f);
      *wet = (click_out + (noise_lp - noise_hp)) * env_lp * level;
      wet += stride;
    };
    const float hp_step = (rate2 ? 0.0784f : 0.04f) * (click_lp - click_hp);
    if (!width && click_lp == 1.0f && click_hp + hp_step == click_hp) {
      if (rate2) {
        for (; size >= 2; size -= 2) {
          step(true);
          step(true);
        }
      } else {
        const float d = g * (((one - click_hp) - r * s1 - g * s1 - s2) * h);
        const float bp = d + s1;
        const float out = g * bp + s2;
        // The scales are exact while neither product is subnormal.
        if (d + bp == s1 && g * bp + out == s2 && env_lp > 1.0e-20f &&
            (level == 0.0f || level > 1.0e-10f)) {
          const float unit = 4294967296.0f;
          rest = out * unit;
          rest_level = level * word_scale;
          noise_lp *= unit;
          noise_hp *= unit;
          for (size_t n = size >> 1; n; --n) {
            quiet();
            quiet();
          }
          size &= 1;
          noise_lp *= word_scale;
          noise_hp *= word_scale;
        }
      }
    }
    while (size) {
      step(false);
      --size;
    }
    transient_env_ = env;
    transient_env_lp_ = env_lp;
    click_.lp_ = click_lp;
    click_.hp_ = click_hp;
    click_.state_1_ = s1;
    click_.state_2_ = s2;
    noise_.lp_ = noise_lp;
    noise_.hp_ = noise_hp;
    return rng;
  }

  // The oscillator, its envelopes and the output filter. The transient is
  // already in the output. Returns the random state after the block.
  template <bool rate2>
  __attribute__((noinline)) uint32_t RenderBody(
      uint32_t rng, float f0_increment, float fm_decay, float body_decay,
      float fm_amount, float dirtiness, float tone_f, float* out,
      size_t size) {
#pragma clang fp reassociate(off)
    // Both random words of a pair are drawn at each step, then the pair
    // of the transient is skipped.
    uint32_t multiplier = 1664525u * 1664525u;
    uint32_t increment = 1013904223u * (1664525u + 1u);
    // Hold the phase noise in units of the random words. The powers of two
    // cancel in the product with dirtiness. A step of the noise is a
    // multiple of 2^-65 and dirtiness is zero or at least 2^-30, so all of
    // these products are normal numbers and round as before.
    const float unit = rate2 ? 8589934592.0f : 4294967296.0f;
    float noise = phase_noise_ * unit;
    float dirt = dirtiness * (1.0f / unit);
    float noise_center = -0.5f * unit;
    float noise_f = rate2 ? 0.003996f : 0.002f;
    float env_f = rate2 ? 0.19f : 0.1f;
    float clean = 1.0f - dirtiness;
    float one = 1.0f, half = 0.5f, quarter = 0.25f, sine_offset = 0.75f;
    float word_scale = 1073741824.0f;
    float bias = 0.6f, drive = -3.0f, two = 2.0f, leak = -0.3f;
    KeepValue(bias, body_decay, one, fm_decay, increment, half, sine_offset,
        word_scale, two, quarter, drive, multiplier, clean, leak, tone_f,
        f0_increment, fm_amount);
#if FM1_PLAITS_SINE_PAIRS
    const float* table = fm1_sine_pairs;
    KeepValue(table);
#else
    const float* table = lut_sine;
    const float* slopes = fm1_sine_slopes;
    KeepValue(table, slopes);
#endif
    float phase = phase_;
    float fm = fm_;
    float fm_lp = fm_lp_;
    float env = body_env_;
    float env_lp = body_env_lp_;
    float f0 = rate2 ? 2.0f * f0_ : f0_;
    float low = tone_lp_;
    float previous = rate2_previous_output_;
    const auto step = [&](bool steady) __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
      float random;
      if (rate2) {
        const float a = static_cast<float>(KitRandomWord(&rng));
        const float b = static_cast<float>(KitRandomWord(&rng));
        random = a + b;
      } else {
        random = static_cast<float>(rng);
      }
      rng = rng * multiplier + increment;
      if (!steady) f0 += f0_increment;
      random += noise_center;
      random -= noise;
      random *= noise_f;
      noise += random;
      fm *= fm_decay;
      float increment = f0 * (one + fm_amount * fm_lp);
      if (!steady) increment = FiniteMin(increment, rate2 ? one : half);
      float midpoint = phase + (rate2 ? half * increment : increment);
      if (rate2) {
        if (midpoint >= one) midpoint -= one;
        phase += increment;
        if (phase >= one) phase -= one;
      } else {
        phase = midpoint;
      }
      float fd = fm - fm_lp;
      fd *= env_f;
      fm_lp += fd;
      env *= body_decay;
      float ed = env - env_lp;
      const float jitter = noise * dirt;
      float ph = midpoint + jitter;
      ed *= env_f;
      env_lp += ed;
      if (rate2) {
        if (ph >= one) ph -= one;
      } else if (__builtin_expect(phase >= one || ph >= one, 0)) {
        // The modulated and clean phases wrap separately. If the clean
        // phase wraps, apply jitter only after rounding its subtraction.
        if (phase >= one) {
          phase -= one;
          ph = phase + jitter;
        }
        if (ph >= one) ph -= one;
      }
      // For ph in [0.5, 1], 1 - ph is exact. The triangle is held at a
      // quarter of its size, which scales the quotient by one.
      float triangle = one - ph;
      triangle = FiniteMin(ph, triangle);
      triangle -= quarter;
      float twice = triangle + triangle;
      float bend = quarter + __builtin_fabsf(triangle);
      // The sum is in [1/2, 2) and a multiple of 2^-24, so its word is exact.
      float turn = ph + sine_offset;
      turn *= word_scale;
      const uint32_t word = static_cast<int32_t>(turn);
      float dry_gain = leak * env_lp;
      float transient = *out;
      float sine = twice / bend;
      uint32_t index = (word >> 21) & ((1 << kSineLUTBits) - 1);
      __asm__("" : "+r"(index));
#if FM1_PLAITS_SINE_PAIRS
      const float* pair = table + 2 * index;
      __asm__("" : "+r"(pair));
      float l = pair[0];
      float delta = pair[1];
      float part = static_cast<float>(word << 11);
      delta *= part;
      l += delta;
      l -= sine;
      l *= clean;
      sine += l;
      sine -= bias;
      sine *= env_lp;
      float body = drive * sine;
      float knee = two + __builtin_fabsf(sine);
      body /= knee;
      body += dry_gain;
      body -= transient;
      body -= low;
      body *= tone_f;
      low += body;
#else
      float l = table[index];
      // Finish interpolating the clean sine before blending it with
      // the distorted one. Apply the VCA before the transient.
      const float delta = slopes[index] * static_cast<float>(word << 11);
      const float shape = (sine + clean * ((l + delta) - sine)) - bias;
      const float value = shape * env_lp;
      const float body = drive * value / (two + __builtin_fabsf(value));
      const float error = ((body + dry_gain) - transient) - low;
      low += tone_f * error;
#endif
      if (rate2) {
        *out++ = previous + quarter * (low - previous);
        *out++ = previous + sine_offset * (low - previous);
        previous = low;
      } else {
        *out++ = low;
      }
    };
    // Both FM states only fall towards zero, so the pitch of a steady
    // block is highest now. Ramps and clipped pitches step one by one.
    if (!rate2 && f0 + f0_increment == f0 &&
        f0 * (one + fm_amount * std::max(fm, fm_lp)) < 0.499f) {
      const size_t pairs = size >> 1;
      if (pairs) {
        // The phase is held in units of 2^-30 here, so the sine word needs
        // no scale. This only moves values up, away from the subnormal range.
        const float turn_unit = 1073741824.0f;
        // The assembly loads these by offset, next to float operations.
        struct {
          uint32_t multiplier, increment;
          float noise_center, noise_f, fm_decay, fm_amount, one, f0, env_f;
          float body_decay, dirt, quarter, sine_offset;
          uint32_t exponent;
          const float* table;
          float clean, bias, drive, two, leak, tone_f, fm;
        } data = {
          multiplier, increment,
          noise_center, noise_f, fm_decay, fm_amount, 1.0f, f0 * turn_unit,
          env_f, body_decay, dirt * turn_unit, 0.25f * turn_unit,
          0.75f * turn_unit, 1u << 23, fm1_sine_pairs, clean, bias, drive,
          two, leak, tone_f, fm
        };
        register float low_r __asm__("r5") = low;
        register float* out_r __asm__("r6") = out;
        register void* constants __asm__("r7") =
            reinterpret_cast<char*>(&data) + 64;
        register float noise_r __asm__("r8") = noise;
        register float fm_lp_r __asm__("r9") = fm_lp;
        register float env_lp_r __asm__("r10") = env_lp;
        register float phase_r __asm__("r11") = phase * turn_unit;
        register size_t n __asm__("r12") = pairs;
        register uint32_t rng_r __asm__("r13") = rng;
        register float cycle_r __asm__("r14") = turn_unit;
        register float env_r __asm__("r15") = env;
        // The steps of the function above, twice. The quotient of the bent
        // sine is doubled by halving its divisor in the exponent. That is
        // exact, as the divisor is at least a quarter turn. The table of
        // 512 pairs is aligned to its 4096 bytes, so the index is inserted
        // into its address.
        __asm__ volatile(
            ".Lbody%=:\n"
            "r0 = utof(r13)\n"
            "r1 = [r7+-64]\n"
            "r2 = [r7+-60]\n"
            "r13 = r13 * r1\n"
            "r13 = r13 + r2\n"
            "r3 = [r7+-56]\n"
            "r0 = r0 + r3 (f)\n"
            "r0 = r0 - r8 (f)\n"
            "r4 = [r7+-52]\n"
            "r0 = r0 * r4 (f)\n"
            "r8 = r8 + r0 (f)\n"
            "r1 = [r7+20]\n"
            "r3 = [r7+-48]\n"
            "r1 = r1 * r3 (f)\n"
            "[r7+20] = r1\n"
            "r1 = r1 - r9 (f)\n"
            "r2 = [r7+-44]\n"
            "r2 = r2 * r9 (f)\n"
            "r3 = [r7+-40]\n"
            "r2 = r3 + r2 (f)\n"
            "r4 = [r7+-36]\n"
            "r2 = r4 * r2 (f)\n"
            "r11 = r11 + r2 (f)\n"
            "r4 = [r7+-32]\n"
            "r1 = r1 * r4 (f)\n"
            "r9 = r9 + r1 (f)\n"
            "r3 = [r7+-28]\n"
            "r15 = r15 * r3 (f)\n"
            "r0 = r15 - r10 (f)\n"
            "r0 = r0 * r4 (f)\n"
            "r10 = r10 + r0 (f)\n"
            "r2 = [r7+-24]\n"
            "r2 = r8 * r2 (f)\n"
            "r3 = r11 + r2 (f)\n"
            "iff (r11 >= r14) goto .Lwrap0%=\n"
            "iff (r3 >= r14) goto .Lwrap0%=\n"
            ".Lin0%=:\n"
            "r1 = [r7+-16]\n"
            "r1 = r3 + r1 (f)\n"
            "r0 = r14 - r3 (f)\n"
            "r1 = ftoi(r1) (trunc)\n"
            "r4 = [r7+-8]\n"
            "r0 = fmin(r3, r0)\n"
            "r2 = r1 >> 21\n"
            "r1 = r1 << 11\n"
            "r4 <= insert(r2, p:3, l:9)\n"
            "r2 = [r7+-20]\n"
            "r1 = utof(r1)\n"
            "r0 = r0 - r2 (f)\n"
            "r3 = r0 & 0x7FFFFFFF\n"
            "r3 = r2 + r3 (f)\n"
            "r2 = [r4+4]\n"
            "r2 = r2 * r1 (f)\n"
            "r4 = [r4+0]\n"
            "r1 = [r7+-12]\n"
            "r3 = r3 - r1\n"
            "r2 = r4 + r2 (f)\n"
            "r0 = r0 / r3 (f)\n"
            "r2 = r2 - r0 (f)\n"
            "r3 = [r7+-4]\n"
            "r2 = r2 * r3 (f)\n"
            "r0 = r0 + r2 (f)\n"
            "r4 = [r7+0]\n"
            "r0 = r0 - r4 (f)\n"
            "r0 = r0 * r10 (f)\n"
            "r1 = [r7+4]\n"
            "r1 = r1 * r0 (f)\n"
            "r0 = r0 & 0x7FFFFFFF\n"
            "r2 = [r7+8]\n"
            "r0 = r2 + r0 (f)\n"
            "r1 = r1 / r0 (f)\n"
            "r3 = [r7+12]\n"
            "r3 = r3 * r10 (f)\n"
            "r1 = r1 + r3 (f)\n"
            "r4 = [r6+0]\n"
            "r1 = r1 - r4 (f)\n"
            "r1 = r1 - r5 (f)\n"
            "r2 = [r7+16]\n"
            "r1 = r1 * r2 (f)\n"
            "r5 = r5 + r1 (f)\n"
            "[r6++=4] = r5\n"
            "r0 = utof(r13)\n"
            "r1 = [r7+-64]\n"
            "r2 = [r7+-60]\n"
            "r13 = r13 * r1\n"
            "r13 = r13 + r2\n"
            "r3 = [r7+-56]\n"
            "r0 = r0 + r3 (f)\n"
            "r0 = r0 - r8 (f)\n"
            "r4 = [r7+-52]\n"
            "r0 = r0 * r4 (f)\n"
            "r8 = r8 + r0 (f)\n"
            "r1 = [r7+20]\n"
            "r3 = [r7+-48]\n"
            "r1 = r1 * r3 (f)\n"
            "[r7+20] = r1\n"
            "r1 = r1 - r9 (f)\n"
            "r2 = [r7+-44]\n"
            "r2 = r2 * r9 (f)\n"
            "r3 = [r7+-40]\n"
            "r2 = r3 + r2 (f)\n"
            "r4 = [r7+-36]\n"
            "r2 = r4 * r2 (f)\n"
            "r11 = r11 + r2 (f)\n"
            "r4 = [r7+-32]\n"
            "r1 = r1 * r4 (f)\n"
            "r9 = r9 + r1 (f)\n"
            "r3 = [r7+-28]\n"
            "r15 = r15 * r3 (f)\n"
            "r0 = r15 - r10 (f)\n"
            "r0 = r0 * r4 (f)\n"
            "r10 = r10 + r0 (f)\n"
            "r2 = [r7+-24]\n"
            "r2 = r8 * r2 (f)\n"
            "r3 = r11 + r2 (f)\n"
            "iff (r11 >= r14) goto .Lwrap1%=\n"
            "iff (r3 >= r14) goto .Lwrap1%=\n"
            ".Lin1%=:\n"
            "r1 = [r7+-16]\n"
            "r1 = r3 + r1 (f)\n"
            "r0 = r14 - r3 (f)\n"
            "r1 = ftoi(r1) (trunc)\n"
            "r4 = [r7+-8]\n"
            "r0 = fmin(r3, r0)\n"
            "r2 = r1 >> 21\n"
            "r1 = r1 << 11\n"
            "r4 <= insert(r2, p:3, l:9)\n"
            "r2 = [r7+-20]\n"
            "r1 = utof(r1)\n"
            "r0 = r0 - r2 (f)\n"
            "r3 = r0 & 0x7FFFFFFF\n"
            "r3 = r2 + r3 (f)\n"
            "r2 = [r4+4]\n"
            "r2 = r2 * r1 (f)\n"
            "r4 = [r4+0]\n"
            "r1 = [r7+-12]\n"
            "r3 = r3 - r1\n"
            "r2 = r4 + r2 (f)\n"
            "r0 = r0 / r3 (f)\n"
            "r2 = r2 - r0 (f)\n"
            "r3 = [r7+-4]\n"
            "r2 = r2 * r3 (f)\n"
            "r0 = r0 + r2 (f)\n"
            "r4 = [r7+0]\n"
            "r0 = r0 - r4 (f)\n"
            "r0 = r0 * r10 (f)\n"
            "r1 = [r7+4]\n"
            "r1 = r1 * r0 (f)\n"
            "r0 = r0 & 0x7FFFFFFF\n"
            "r2 = [r7+8]\n"
            "r0 = r2 + r0 (f)\n"
            "r1 = r1 / r0 (f)\n"
            "r3 = [r7+12]\n"
            "r3 = r3 * r10 (f)\n"
            "r1 = r1 + r3 (f)\n"
            "r4 = [r6+0]\n"
            "r1 = r1 - r4 (f)\n"
            "r1 = r1 - r5 (f)\n"
            "r2 = [r7+16]\n"
            "r1 = r1 * r2 (f)\n"
            "r5 = r5 + r1 (f)\n"
            "[r6++=4] = r5\n"
            "if (--r12 != 0) goto .Lbody%=\n"
            "goto .Lrest%=\n"
            ".Lwrap0%=:\n"
            "iff (r11 < r14) goto .Lheld0%=\n"
            "r11 = r11 - r14 (f)\n"
            "r3 = r11 + r2 (f)\n"
            ".Lheld0%=:\n"
            "iff (r3 < r14) goto .Lin0%=\n"
            "r3 = r3 - r14 (f)\n"
            "if (r7 != 0) goto .Lin0%=\n"
            ".Lwrap1%=:\n"
            "iff (r11 < r14) goto .Lheld1%=\n"
            "r11 = r11 - r14 (f)\n"
            "r3 = r11 + r2 (f)\n"
            ".Lheld1%=:\n"
            "iff (r3 < r14) goto .Lin1%=\n"
            "r3 = r3 - r14 (f)\n"
            "if (r7 != 0) goto .Lin1%=\n"
            ".Lrest%=:\n"
            : "+r"(low_r), "+r"(out_r), "+r"(noise_r), "+r"(fm_lp_r),
              "+r"(env_lp_r), "+r"(phase_r), "+r"(n), "+r"(rng_r),
              "+r"(env_r)
            : "r"(constants), "r"(cycle_r)
            : "r0", "r1", "r2", "r3", "r4", "memory");
        low = low_r;
        out = out_r;
        noise = noise_r;
        fm_lp = fm_lp_r;
        env_lp = env_lp_r;
        phase = phase_r * (1.0f / turn_unit);
        rng = rng_r;
        fm = data.fm;
        env = env_r;
        size &= 1;
      }
    }
    while (__builtin_expect(size != 0, rate2)) {
      step(false);
      --size;
    }
    phase_ = phase;
    phase_noise_ = noise * (1.0f / unit);
    fm_ = fm;
    fm_lp_ = fm_lp;
    body_env_ = env;
    body_env_lp_ = env_lp;
    f0_ = f0;
    tone_lp_ = low;
    if (rate2) rate2_previous_output_ = previous;
    return rng;
  }
#endif

  inline float DistortedSine(float phase, float phase_noise, float dirtiness) {
    phase += phase_noise * dirtiness;
    MAKE_INTEGRAL_FRACTIONAL(phase);
    phase = phase_fractional;
    float triangle = FiniteMin(phase, 1.0f - phase) * 4.0f - 1.0f;
    float sine = 2.0f * triangle / (1.0f + __builtin_fabsf(triangle));
    float clean_sine = Sine(phase + 0.75f);
    return sine + (1.0f - dirtiness) * (clean_sine - sine);
  }
  
  inline float TransistorVCA(float s, float gain) {
    s = (s - 0.6f) * gain;
    return 3.0f * s / (2.0f + __builtin_fabsf(s)) + gain * 0.3f;
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float dirtiness,
      float fm_envelope_amount,
      float fm_envelope_decay,
      float* out,
      size_t size) {
    RenderShared<false>(false, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size, nullptr);
  }

  void Render(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    RenderShared<true>(false, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
        local_random_state);
  }

  template <bool local_random>
  void RenderRate2(
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    RenderShared<local_random>(true, sustain, trigger, accent, f0, tone, decay,
        dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
        local_random_state);
  }

  // rate2 is a template parameter so the per-sample loop carries no
  // run-time rate tests; RenderShared dispatches.
  template <bool local_random>
  void RenderShared(
      bool rate2,
      bool sustain, bool trigger, float accent, float f0, float tone,
      float decay, float dirtiness, float fm_envelope_amount,
      float fm_envelope_decay, float* out, size_t size,
      uint32_t* local_random_state) {
    if (rate2) {
      RenderSharedImpl<local_random, true>(sustain, trigger, accent, f0, tone,
          decay, dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
          local_random_state);
    } else {
      RenderSharedImpl<local_random, false>(sustain, trigger, accent, f0, tone,
          decay, dirtiness, fm_envelope_amount, fm_envelope_decay, out, size,
          local_random_state);
    }
  }

  template <bool local_random, bool rate2>
  void RenderSharedImpl(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      float dirtiness,
      float fm_envelope_amount,
      float fm_envelope_decay,
      float* out,
      size_t size,
      uint32_t* local_random_state) {
    // This shared kernel is not inlined, so the engine's constant does not
    // reach it; drop the unreachable sustain branch here (plaits_config.h).
    sustain = false;
    const size_t updates = rate2 ? (size >> 1) : size;
    if (!updates) return;

    PrepareCoefficients(tone, decay, fm_envelope_decay);
    const float fm_decay = cached_fm_coefficient_;
    const float fm_decay_rate2 = fm_decay * fm_decay;
    const float body_env_decay = cached_body_coefficient_;
    const float body_env_decay_rate2 = body_env_decay * body_env_decay;
    const float transient_env_decay = 1.0f - 1.0f / (0.005f * kSampleRate);
    const float transient_env_decay_rate2 =
        transient_env_decay * transient_env_decay;
    const float tone_f = FiniteMin(4.0f * f0 * cached_tone_ratio_, 1.0f);
    const float tone_f_rate2 = 1.0f - (1.0f - tone_f) * (1.0f - tone_f);
    const float transient_level = tone;
    dirtiness *= FiniteMax(1.0f - 8.0f * f0, 0.0f);
    decay *= decay;

    if (trigger) {
      fm_ = 1.0f;
      body_env_ = transient_env_ = 0.3f + 0.7f * accent;
      body_env_pulse_width_ = kSampleRate * 0.001f;
      fm_pulse_width_ = kSampleRate * 0.0013f;
    }

    const float gain_target = accent * decay;
    float gain_value = sustain_gain_;
    const float gain_increment = (gain_target - sustain_gain_) /
        static_cast<float>(updates);
    float f0_value = rate2 ? 2.0f * f0_ : f0_;
    const float f0_target = rate2 ? 2.0f * f0 : f0;
    const float f0_increment = (f0_target - f0_value) /
        static_cast<float>(updates);

    // All per-sample state lives in locals and is written back below. The
    // arithmetic and its order are those of the member version.
    float previous_output = rate2_previous_output_;
    float phase = phase_;
    float phase_noise = phase_noise_;
    float fm_state = fm_;
    float fm_lp = fm_lp_;
    float body_env = body_env_;
    float body_env_lp = body_env_lp_;
    float transient_env = transient_env_;
    float transient_env_lp = transient_env_lp_;
    float tone_lp = tone_lp_;
    int body_pulse_width = body_env_pulse_width_;
    int fm_pulse_width = fm_pulse_width_;
    uint32_t rng = local_random ? *local_random_state : 0u;
    float click_lp = click_.lp_;
    float click_hp = click_.hp_;
    float click_s1 = click_.state_1_;
    float click_s2 = click_.state_2_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Both rates have fixed click coefficients. Let R3 fold the
    // existing SVF calculation, with no per-block cache lookup.
    stmlib::Svf click_filter;
    click_filter.set_f_q_uncached<stmlib::FREQUENCY_FAST>(
        (rate2 ? 10000.0f : 5000.0f) / kSampleRate, 2.0f);
#else
    if (rate2) click_.SetRate2(); else click_.SetFullRate();
    const stmlib::Svf& click_filter = click_.filter_;
#endif
    const float click_g = click_filter.g();
    const float click_r = click_filter.r();
    const float click_h = click_filter.h();
    float noise_lp = noise_.lp_;
    float noise_hp = noise_.hp_;

    auto render_update = [&](bool tail) __attribute__((always_inline)) {
      if (rate2) {
        const float random_a = KitRandomFloat<local_random>(&rng);
        const float random_b = KitRandomFloat<local_random>(&rng);
        const float phase_noise_input = 0.5f * (random_a + random_b) - 0.5f;
        ONE_POLE(phase_noise, phase_noise_input, 0.003996f);
      } else {
        ONE_POLE(phase_noise,
            KitRandomFloat<local_random>(&rng) - 0.5f, 0.002f);
      }

      float mix = 0.0f;
      if (rate2) f0_value += f0_increment;
      if (sustain) {
        if (!rate2) f0_value += f0_increment;
        phase += f0_value;
        if (phase >= 1.0f) {
          phase -= 1.0f;
        }
        const float body = DistortedSine(phase, phase_noise, dirtiness);
        gain_value += gain_increment;
        mix -= TransistorVCA(body, gain_value);
      } else {
        float phase_midpoint = phase;
        if (!tail && fm_pulse_width) {
          if (rate2) {
            fm_pulse_width = fm_pulse_width > 2 ? fm_pulse_width - 2 : 0;
          } else {
            --fm_pulse_width;
          }
          phase = phase_midpoint = 0.25f;
        } else {
          if (!rate2) f0_value += f0_increment;
          fm_state *= rate2 ? fm_decay_rate2 : fm_decay;
          const float fm = 1.0f + fm_envelope_amount * 3.5f * fm_lp;
          const float step = FiniteMin(f0_value * fm, rate2 ? 1.0f : 0.5f);
          phase_midpoint += rate2 ? 0.5f * step : step;
          if (phase_midpoint >= 1.0f) phase_midpoint -= 1.0f;
          phase += step;
          if (phase >= 1.0f) phase -= 1.0f;
        }

        if (!tail && body_pulse_width) {
          if (rate2) {
            body_pulse_width = body_pulse_width > 2 ? body_pulse_width - 2 : 0;
          } else {
            --body_pulse_width;
          }
        } else {
          body_env *= rate2 ? body_env_decay_rate2 : body_env_decay;
          transient_env *= rate2 ? transient_env_decay_rate2 : transient_env_decay;
        }

        const float envelope_lp_f = rate2 ? 0.19f : 0.1f;
        ONE_POLE(body_env_lp, body_env, envelope_lp_f);
        ONE_POLE(transient_env_lp, transient_env, envelope_lp_f);
        ONE_POLE(fm_lp, fm_state, envelope_lp_f);

        const float body = DistortedSine(phase_midpoint, phase_noise, dirtiness);
        const float click_in = (!tail && body_pulse_width) ? 0.0f : 1.0f;
        float click_out;
        float noise_out;
        if (rate2) {
          SLOPE(click_lp, click_in, 0.75f, 0.19f);
          ONE_POLE(click_hp, click_lp, 0.0784f);
        } else {
          SLOPE(click_lp, click_in, 0.5f, 0.1f);
          ONE_POLE(click_hp, click_lp, 0.04f);
        }
        {
          const float in = click_lp - click_hp;
          float hp, bp, lp;
          hp = (in - click_r * click_s1 - click_g * click_s1 - click_s2) * click_h;
          bp = click_g * hp + click_s1;
          click_s1 = click_g * hp + bp;
          lp = click_g * bp + click_s2;
          click_s2 = click_g * bp + lp;
          click_out = lp;
        }
        if (rate2) {
          const float sample = 0.5f * (
              KitRandomFloat<local_random>(&rng) +
              KitRandomFloat<local_random>(&rng));
          ONE_POLE(noise_lp, sample, 0.0975f);
          ONE_POLE(noise_hp, noise_lp, 0.009975f);
        } else {
          const float sample = KitRandomFloat<local_random>(&rng);
          ONE_POLE(noise_lp, sample, 0.05f);
          ONE_POLE(noise_hp, noise_lp, 0.005f);
        }
        noise_out = noise_lp - noise_hp;
        const float transient = click_out + noise_out;
        mix -= TransistorVCA(body, body_env_lp);
        mix -= transient * transient_env_lp * transient_level;
      }

      ONE_POLE(tone_lp, mix, rate2 ? tone_f_rate2 : tone_f);
      if (rate2) {
        const float current_output = tone_lp;
        *out++ = previous_output + 0.25f * (current_output - previous_output);
        *out++ = previous_output + 0.75f * (current_output - previous_output);
        previous_output = current_output;
      } else {
        *out++ = tone_lp;
      }
    };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (local_random && !sustain) {
#pragma clang fp reassociate(off)
      // Full rate uses one draw for phase and one for noise. The
      // half-rate kit uses a pair for each. Compose two KitRandomWord
      // steps modulo 2^32 to keep the two passes on the same sequence.
      constexpr uint32_t multiplier = 1664525u * 1664525u;
      constexpr uint32_t increment = 1013904223u * (1664525u + 1u);
      uint32_t phase_rng = rng;
      if (!rate2) KitRandomWord(&phase_rng);
      const size_t n = updates;
      const int width_step = rate2 ? 2 : 1;
      // The transient pass leaves rng at the end of the block.
      rng = RenderTransient<rate2>(rng, transient_level, out, n);
      const auto held_updates = [&](int width) {
        return static_cast<size_t>(rate2 ? (width + 1) >> 1 : width);
      };
      for (size_t left = n; left; ) {
        // The pulses last a whole number of updates. A held phase is one at
        // a frequency of zero, and a held envelope decays by one.
        const bool phase_held = fm_pulse_width_ != 0;
        const bool body_held = body_env_pulse_width_ != 0;
        size_t m = left;
        if (phase_held) m = std::min(m, held_updates(fm_pulse_width_));
        if (body_held) m = std::min(m, held_updates(body_env_pulse_width_));
        left -= m;
        float ramp = f0_;
        if (phase_held) {
          phase_ = 0.25f;
          f0_ = 0.0f;
          // The kit ramp advances through the held pulse. Full rate
          // starts its ramp on the first free-running sample.
          if (rate2) {
#pragma clang loop unroll(disable)
            for (size_t j = 0; j < m; ++j) ramp += 0.5f * f0_increment;
          }
        }
        phase_rng = RenderBody<rate2>(
            phase_rng, phase_held ? 0.0f : f0_increment,
            phase_held ? 1.0f : rate2 ? fm_decay_rate2 : fm_decay,
            body_held ? 1.0f : rate2 ? body_env_decay_rate2 : body_env_decay,
            fm_envelope_amount * 3.5f, dirtiness,
            rate2 ? tone_f_rate2 : tone_f, out, m);
        out += rate2 ? 2 * m : m;
        if (phase_held) f0_ = ramp;
        const int elapsed = static_cast<int>(m) * width_step;
        fm_pulse_width_ = std::max(0, fm_pulse_width_ - elapsed);
        body_env_pulse_width_ = std::max(0, body_env_pulse_width_ - elapsed);
      }
      *local_random_state = rng;
      sustain_gain_ = gain_value;
      if (rate2) f0_ = f0;
      return;
    }
#endif
    {
      size_t i = 0;
      // Trigger pulses (about 1 ms) first, then the pulse-free tail.
      for (; i < updates && (fm_pulse_width || body_pulse_width); ++i) {
        render_update(false);
      }
      for (; i < updates; ++i) {
        render_update(true);
      }
    }
    phase_ = phase;
    phase_noise_ = phase_noise;
    fm_ = fm_state;
    fm_lp_ = fm_lp;
    body_env_ = body_env;
    body_env_lp_ = body_env_lp;
    transient_env_ = transient_env;
    transient_env_lp_ = transient_env_lp;
    tone_lp_ = tone_lp;
    body_env_pulse_width_ = body_pulse_width;
    fm_pulse_width_ = fm_pulse_width;
    if (local_random) *local_random_state = rng;
    click_.lp_ = click_lp;
    click_.hp_ = click_hp;
    click_.state_1_ = click_s1;
    click_.state_2_ = click_s2;
    noise_.lp_ = noise_lp;
    noise_.hp_ = noise_hp;
    sustain_gain_ = gain_value;
    f0_ = rate2 ? f0 : f0_value;
    rate2_previous_output_ = rate2 ? previous_output : rate2_previous_output_;
  }


  // What a kick carries from one full-rate render to the next. The
  // coefficients are recomputed by the next render. The sustain gain is never
  // used, and the previous half-rate output belongs to the kit.
  struct SavedState {
    float f0;
    float phase;
    float phase_noise;
    float fm;
    float fm_lp;
    float body_env;
    float body_env_lp;
    float transient_env;
    float transient_env_lp;
    float tone_lp;
    float click_lp;
    float click_hp;
    stmlib::Svf::History click_filter;
    float noise_lp;
    float noise_hp;
    int32_t body_env_pulse_width;
    int32_t fm_pulse_width;
  };

  void SaveState(SavedState* dest) const {
    dest->f0 = f0_;
    dest->phase = phase_;
    dest->phase_noise = phase_noise_;
    dest->fm = fm_;
    dest->fm_lp = fm_lp_;
    dest->body_env = body_env_;
    dest->body_env_lp = body_env_lp_;
    dest->transient_env = transient_env_;
    dest->transient_env_lp = transient_env_lp_;
    dest->tone_lp = tone_lp_;
    dest->click_lp = click_.lp_;
    dest->click_hp = click_.hp_;
    dest->click_filter.s1 = click_.state_1_;
    dest->click_filter.s2 = click_.state_2_;
    dest->noise_lp = noise_.lp_;
    dest->noise_hp = noise_.hp_;
    dest->body_env_pulse_width = body_env_pulse_width_;
    dest->fm_pulse_width = fm_pulse_width_;
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    f0_ = src.f0;
    phase_ = src.phase;
    phase_noise_ = src.phase_noise;
    fm_ = src.fm;
    fm_lp_ = src.fm_lp;
    body_env_ = src.body_env;
    body_env_lp_ = src.body_env_lp;
    transient_env_ = src.transient_env;
    transient_env_lp_ = src.transient_env_lp;
    tone_lp_ = src.tone_lp;
    click_.lp_ = src.click_lp;
    click_.hp_ = src.click_hp;
    click_.state_1_ = src.click_filter.s1;
    click_.state_2_ = src.click_filter.s2;
    noise_.lp_ = src.noise_lp;
    noise_.hp_ = src.noise_hp;
    body_env_pulse_width_ = src.body_env_pulse_width;
    fm_pulse_width_ = src.fm_pulse_width;
  }

 private:
  float f0_;
  float phase_;
  float phase_noise_;

  float fm_;
  float fm_lp_;
  float body_env_;
  float body_env_lp_;
  float transient_env_;
  float transient_env_lp_;
  
  float sustain_gain_;
  float rate2_previous_output_;
  
  float tone_lp_;
  
  SyntheticBassDrumClick click_;
  SyntheticBassDrumAttackNoise noise_;

  // These are the only expensive control calculations. Both rates
  // use the same base coefficients, including on odd kit slices.
  __attribute__((noinline)) void PrepareCoefficients(
      float tone, float decay, float fm_decay) {
    if (!coefficient_cache_valid_ || cached_decay_ != decay ||
        cached_tone_ != tone) {
      cached_decay_ = decay;
      cached_tone_ = tone;
      decay *= decay;
      {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // The original ratio cache rounded the product of the two
        // pitch tables before applying the decay scale.
#pragma clang fp reassociate(off)
#endif
        cached_body_coefficient_ = 1.0f - 1.0f / (0.02f * kSampleRate) *
            stmlib::SemitonesToRatio(-decay * 60.0f);
      }
      cached_tone_ratio_ = stmlib::SemitonesToRatio(tone * 108.0f);
    }
    if (!coefficient_cache_valid_ || cached_fm_decay_ != fm_decay) {
      cached_fm_decay_ = fm_decay;
      fm_decay *= fm_decay;
      cached_fm_coefficient_ = 1.0f - 1.0f /
          (0.008f * (1.0f + fm_decay * 4.0f) * kSampleRate);
    }
    coefficient_cache_valid_ = true;
  }

  float cached_decay_;
  float cached_body_coefficient_;
  float cached_tone_;
  float cached_tone_ratio_;
  float cached_fm_decay_;
  float cached_fm_coefficient_;
  bool coefficient_cache_valid_;

  int body_env_pulse_width_;
  int fm_pulse_width_;
  
  DISALLOW_COPY_AND_ASSIGN(SyntheticBassDrum);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_SYNTHETIC_BASS_DRUM_H_
