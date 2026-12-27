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
// Sinewave multiplied by and sync'ed to a carrier.

#ifndef PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/linear_run.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    FM1_PLAITS_SINE_PAIRS && !FM1_SIX_OP_SINE_SLOPE_TEST
#define PLAITS_Z_KERNELS 1
#endif

namespace plaits {

#if PLAITS_Z_KERNELS
// Scheduled loops for R3, generated: each memory access shares an issue slot with arithmetic. The operations and their
// rounding are those of the C++ loops below, except that a sine is read from
// the paired table, and that powers of two move between factors.
//
// They write the pending sample, advance the phases and compute the next one.
// They stop once the output is full, or with the ramp and carrier advanced
// and the formant not, before a reset or a change of half cycle.
//
// In the first half cycle the ramp and the carrier are the same number. With
// a shape below one half, the contour reads the same sine as the ramp.
struct ZConstants {
  const float* end;
  const float* sine;
  float f0;
  float f1;
  float half;
  float quarter;
  float cycle;
  float shift;
  float offset;
  float one;
  float offset2;
  float shape;
  float coff;
  float rgain;
  float cshift;
  float cbase;
  float climit;
  // The loops reach every field with a short load from here.
  const void* origin() const { return &sine; }
};

static __attribute__((always_inline)) inline void R3_z0(
    const void* constants,
    float& ramp,
    float& formant,
    float& next,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r10 __asm__("r10") = ramp;
  register float r11 __asm__("r11") = formant;
  register float r2 __asm__("r2") = next;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r6 = [r0+16]\n"
      "r5 = [r0+4]\n"
      ".Lz0_loop%=:\n"
      "r10 = r10 + r5 (f) #\n"
      "r3 = [r0+12]\n"
      "r8 = r10 + r6 (f) #\n"
      "[r1++=4] = r2\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r2 = [r0+8]\n"
      "iff (r10 >= r3) goto .Lz0_exit0%=\n"
      "r11 = r11 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r12 = utof(r8) #\n"
      "r3 = [r0+20]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r0+24]\n"
      "iff (r11 >= r3) goto .Lz0_o1%=\n"
      ".Lz0_b1%=:\n"
      "r8 = r11 + r4 (f) #\n"
      "r4 = [r0+0]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r3 = [r0+32]\n"
      "r9_r8 <<= 13\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r2+4]\n"
      "r9 = utof(r8) #\n"
      "r6 = [r2+0]\n"
      "r8 = r12 * r5 (f) #\n"
      "r2 = [r0+28]\n"
      "r12 = r6 + r8 (f) #\n"
      "r6 = [r4+4]\n"
      "r8 = r12 - r3 (f) #\n"
      "r5 = [r4+0]\n"
      "r13 = r9 * r6 (f) #\n"
      "r4 = [r0+40]\n"
      "r9 = r12 + r3 (f)\n"
      "r12 = r5 + r13 (f) #\n"
      "r3 = [r0+36]\n"
      "r12 = r12 + r2 (f) #\n"
      "r2 = [r0+44]\n"
      "r9 = r9 * r12 (f) #\n"
      "r5 = [r0+4]\n"
      "r8 = r8 * r4 (f) #\n"
      "r4 = [r0+-4]\n"
      "r8 = r8 + r2 (f) #\n"
      "r6 = [r0+16]\n"
      "r9 = r9 - r3 (f)\n"
      "r2 = r9 * r8 (f)\n"
      "if (r1 == r4) goto .Lz0_done%=\n"
      "r10 = r10 + r5 (f) #\n"
      "r3 = [r0+12]\n"
      "r8 = r10 + r6 (f) #\n"
      "[r1++=4] = r2\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r2 = [r0+8]\n"
      "iff (r10 >= r3) goto .Lz0_exit0%=\n"
      "r11 = r11 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r12 = utof(r8) #\n"
      "r3 = [r0+20]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r0+24]\n"
      "iff (r11 >= r3) goto .Lz0_o2%=\n"
      ".Lz0_b2%=:\n"
      "r8 = r11 + r4 (f) #\n"
      "r4 = [r0+0]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r3 = [r0+32]\n"
      "r9_r8 <<= 13\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r2+4]\n"
      "r9 = utof(r8) #\n"
      "r6 = [r2+0]\n"
      "r8 = r12 * r5 (f) #\n"
      "r2 = [r0+28]\n"
      "r12 = r6 + r8 (f) #\n"
      "r6 = [r4+4]\n"
      "r8 = r12 - r3 (f) #\n"
      "r5 = [r4+0]\n"
      "r13 = r9 * r6 (f) #\n"
      "r4 = [r0+40]\n"
      "r9 = r12 + r3 (f)\n"
      "r12 = r5 + r13 (f) #\n"
      "r3 = [r0+36]\n"
      "r12 = r12 + r2 (f) #\n"
      "r2 = [r0+44]\n"
      "r9 = r9 * r12 (f) #\n"
      "r5 = [r0+4]\n"
      "r8 = r8 * r4 (f) #\n"
      "r4 = [r0+-4]\n"
      "r8 = r8 + r2 (f) #\n"
      "r6 = [r0+16]\n"
      "r9 = r9 - r3 (f)\n"
      "r2 = r9 * r8 (f)\n"
      "if (r1 != r4) goto .Lz0_loop%=\n"
      "goto .Lz0_exit0%=\n"
      ".Lz0_o1%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lz0_b1%=\n"
      ".Lz0_o2%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lz0_b2%=\n"
      ".Lz0_exit0%=:\n"
      ".Lz0_done%=:\n"
      : "+r"(r10), "+r"(r11), "+r"(r2), "+r"(r1)
      : "r"(r0)
      : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r12", "r13", "r14", "r15", "cc", "memory");
  ramp = r10;
  formant = r11;
  next = r2;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_z1(
    const void* constants,
    float& ramp,
    float& carrier,
    float& formant,
    float& next,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r10 __asm__("r10") = ramp;
  register float r12 __asm__("r12") = carrier;
  register float r11 __asm__("r11") = formant;
  register float r4 __asm__("r4") = next;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r7 = [r0+4]\n"
      ".Lz1_loop%=:\n"
      "r10 = r10 + r7 (f) #\n"
      "r2 = [r0+16]\n"
      "r12 = r12 + r7 (f) #\n"
      "r3 = [r0+0]\n"
      "r8 = r10 + r2 (f) #\n"
      "r2 = [r0+52]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+60]\n"
      "r13 = r12 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+24]\n"
      "r14 = utof(r8) #\n"
      "r7 = [r0+12]\n"
      "r8 = ftoi(r13) (trunc) #\n"
      "[r1++=4] = r4\n"
      "iff (r12 >= r6) goto .Lz1_exit0%=\n"
      "iff (r10 >= r7) goto .Lz1_exit0%=\n"
      "r9_r8 <<= 13\n"
      "r13 = utof(r8) #\n"
      "r4 = [r0+8]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r11 = r11 + r4 (f) #\n"
      "r6 = [r3+4]\n"
      "iff (r11 >= r7) goto .Lz1_o1%=\n"
      ".Lz1_b1%=:\n"
      "r8 = r11 + r5 (f) #\n"
      "r4 = [r2+4]\n"
      "r14 = r14 * r6 (f) #\n"
      "r6 = [r0+32]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r5 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r3 = [r3+0]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r0+48]\n"
      "r8 = r3 + r14 (f) #\n"
      "r3 = [r0+-4]\n"
      "r8 = r8 + r6 (f) #\n"
      "r6 = [r5+4]\n"
      "r8 = r8 * r7 (f) #\n"
      "r5 = [r5+0]\n"
      "r14 = r9 * r6 (f) #\n"
      "r6 = [r0+28]\n"
      "r9 = r13 * r4 (f) #\n"
      "r4 = [r0+36]\n"
      "r13 = r5 + r14 (f) #\n"
      "r2 = [r2+0]\n"
      "r13 = r13 + r6 (f) #\n"
      "r5 = [r0+40]\n"
      "r9 = r2 + r9 (f) #\n"
      "r2 = [r0+44]\n"
      "r8 = r8 * r13 (f) #\n"
      "r6 = [r0+56]\n"
      "r8 = r8 - r4 (f) #\n"
      "r7 = [r0+4]\n"
      "r9 = r9 - r6 (f)\n"
      "r9 = r9 * r5 (f)\n"
      "r9 = r9 + r2 (f)\n"
      "r4 = r8 * r9 (f)\n"
      "if (r1 == r3) goto .Lz1_done%=\n"
      "r10 = r10 + r7 (f) #\n"
      "r2 = [r0+16]\n"
      "r12 = r12 + r7 (f) #\n"
      "r3 = [r0+0]\n"
      "r8 = r10 + r2 (f) #\n"
      "r2 = [r0+52]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+60]\n"
      "r13 = r12 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+24]\n"
      "r14 = utof(r8) #\n"
      "r7 = [r0+12]\n"
      "r8 = ftoi(r13) (trunc) #\n"
      "[r1++=4] = r4\n"
      "iff (r12 >= r6) goto .Lz1_exit0%=\n"
      "iff (r10 >= r7) goto .Lz1_exit0%=\n"
      "r9_r8 <<= 13\n"
      "r13 = utof(r8) #\n"
      "r4 = [r0+8]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r11 = r11 + r4 (f) #\n"
      "r6 = [r3+4]\n"
      "iff (r11 >= r7) goto .Lz1_o2%=\n"
      ".Lz1_b2%=:\n"
      "r8 = r11 + r5 (f) #\n"
      "r4 = [r2+4]\n"
      "r14 = r14 * r6 (f) #\n"
      "r6 = [r0+32]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r5 = [r0+0]\n"
      "r9_r8 <<= 13\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r3 = [r3+0]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r0+48]\n"
      "r8 = r3 + r14 (f) #\n"
      "r3 = [r0+-4]\n"
      "r8 = r8 + r6 (f) #\n"
      "r6 = [r5+4]\n"
      "r8 = r8 * r7 (f) #\n"
      "r5 = [r5+0]\n"
      "r14 = r9 * r6 (f) #\n"
      "r6 = [r0+28]\n"
      "r9 = r13 * r4 (f) #\n"
      "r4 = [r0+36]\n"
      "r13 = r5 + r14 (f) #\n"
      "r2 = [r2+0]\n"
      "r13 = r13 + r6 (f) #\n"
      "r5 = [r0+40]\n"
      "r9 = r2 + r9 (f) #\n"
      "r2 = [r0+44]\n"
      "r8 = r8 * r13 (f) #\n"
      "r6 = [r0+56]\n"
      "r8 = r8 - r4 (f) #\n"
      "r7 = [r0+4]\n"
      "r9 = r9 - r6 (f)\n"
      "r9 = r9 * r5 (f)\n"
      "r9 = r9 + r2 (f)\n"
      "r4 = r8 * r9 (f)\n"
      "if (r1 != r3) goto .Lz1_loop%=\n"
      "goto .Lz1_exit0%=\n"
      ".Lz1_o1%=:\n"
      "r11 = r11 - r7 (f)\n"
      "goto .Lz1_b1%=\n"
      ".Lz1_o2%=:\n"
      "r11 = r11 - r7 (f)\n"
      "goto .Lz1_b2%=\n"
      ".Lz1_exit0%=:\n"
      ".Lz1_done%=:\n"
      : "+r"(r10), "+r"(r12), "+r"(r11), "+r"(r4), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r5", "r6", "r7", "r8", "r9", "r13", "r14", "r15", "cc", "memory");
  ramp = r10;
  carrier = r12;
  formant = r11;
  next = r4;
  out = r1;
}
#endif

class ZOscillator {
 public:
  ZOscillator() { }
  ~ZOscillator() { }

  void Init() {
    carrier_phase_ = 0.0f;
    discontinuity_phase_ = 0.0f;
    formant_phase_ = 0.0f;
    next_sample_ = 0.0f;
  
    carrier_frequency_ = 0.0f;
    formant_frequency_ = 0.0f;
    carrier_shape_ = 0.0f;
    mode_ = 0.0f;
  }
  
  __attribute__((always_inline)) inline void Render(
      float carrier_frequency,
      float formant_frequency,
      float carrier_shape,
      float mode,
      float* out,
      size_t size) {
    carrier_frequency = FiniteMin(carrier_frequency, kMaxFrequency * 0.5f);
    formant_frequency = FiniteMin(formant_frequency, kMaxFrequency);
    
    // Phases and the pending sample live in locals for the whole block.
    float carrier_phase = carrier_phase_;
    float discontinuity_phase = discontinuity_phase_;
    float formant_phase = formant_phase_;
    float next_sample = next_sample_;

    const bool held = RampHolds(carrier_frequency_, carrier_frequency, size) &&
        RampHolds(formant_frequency_, formant_frequency, size) &&
        RampHolds(carrier_shape_, carrier_shape, size) &&
        RampHolds(mode_, mode, size);

    if (held) {
      // Controls are steady: no ramps, and everything that depends only on
      // mode and shape is computed once per block (from the current state).
      const float f0 = carrier_frequency_;
      const float f1 = formant_frequency_;
      const float mode = mode_;
      const float carrier_shape = carrier_shape_;
      float offset;
      float phase_shift;
      if (mode < 0.333f) {
        offset = 1.0f;
        phase_shift = 0.25f + mode * 1.50f;
      } else if (mode < 0.666f) {
        phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
        offset = -SamplePhase<false>(phase_shift);
      } else {
        phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
        offset = 0.001f;
      }
      const SteadyControls c = {
          f0, f1, mode, carrier_shape, offset, phase_shift };
      RenderSteady(c, out, size);
      return;
    } else {
      stmlib::ParameterInterpolator carrier_frequency_modulation(
          &carrier_frequency_, carrier_frequency, size);
      stmlib::ParameterInterpolator formant_frequency_modulation(
          &formant_frequency_, formant_frequency, size);
      stmlib::ParameterInterpolator carrier_shape_modulation(
          &carrier_shape_, carrier_shape, size);
      stmlib::ParameterInterpolator mode_modulation(
          &mode_, mode, size);

      while (size--) {
        float this_sample = next_sample;
        next_sample = 0.0f;

        const float f0 = carrier_frequency_modulation.Next();
        const float f1 = formant_frequency_modulation.Next();

        discontinuity_phase += 2.0f * f0;
        carrier_phase += f0;
        const bool reset = discontinuity_phase >= 1.0f;

        if (__builtin_expect(reset, 0)) {
          discontinuity_phase -= 1.0f;
          const float reset_time = discontinuity_phase / (2.0f * f0);

          float carrier_phase_before = carrier_phase >= 1.0f ? 1.0f : 0.5f;
          float carrier_phase_after = carrier_phase >= 1.0f ? 0.0f : 0.5f;
          float before = BeforeReset(
              carrier_phase_before,
              carrier_shape_modulation.subsample(1.0f - reset_time),
              Offset(mode_modulation.subsample(1.0f - reset_time)));
          float after = AfterReset(
              carrier_phase_after,
              carrier_shape_modulation.subsample(1.0f),
              mode_modulation.subsample(1.0f));
          float discontinuity = after - before;
          this_sample += discontinuity * stmlib::ThisBlepSample(reset_time);
          next_sample += discontinuity * stmlib::NextBlepSample(reset_time);
          formant_phase = reset_time * f1;

          if (carrier_phase > 1.0f) {
            carrier_phase = discontinuity_phase * 0.5f;
          }
        } else {
          formant_phase += f1;
          if (formant_phase >= 1.0f) {
            formant_phase -= 1.0f;
          }
        }

        *out++ = this_sample;
        if (carrier_phase >= 1.0f) {
          carrier_phase -= 1.0f;
        }

        next_sample += Z(
            carrier_phase,
            discontinuity_phase,
            formant_phase,
            carrier_shape_modulation.Next(),
            mode_modulation.Next());
      }
    }

    carrier_phase_ = carrier_phase;
    discontinuity_phase_ = discontinuity_phase;
    formant_phase_ = formant_phase;
    next_sample_ = next_sample;
  }

 private:
  // All lookups include an offset of about a quarter cycle or more,
  // including the discontinuity and shape ramps.
  template<bool wrap>
  __attribute__((always_inline)) static inline float SamplePhase(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    return ReadOffsetSine<true>(phase);
#else
    return wrap ? SineWrappedCell(phase) : SineNoWrap(phase);
#endif
  }

  // The phases of a steady block run at the scale of the sine lookup.
  // Scaling a phase and its increment by the same power of two leaves every
  // rounding unchanged.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
  static constexpr float kCycle = 268435456.0f;
  __attribute__((always_inline)) static inline float SampleScaled(float x) {
    return SinePhaseWord(static_cast<uint32_t>(static_cast<int32_t>(x)) << 4);
  }
#else
  static constexpr float kCycle = 1.0f;
  __attribute__((always_inline)) static inline float SampleScaled(float x) {
    return SamplePhase<true>(x);
  }
#endif

  struct SteadyControls {
    float f0;
    float f1;
    float mode;
    float shape;
    float offset;
    float phase_shift;
  };

  PLAITS_COMPACT static __attribute__((noinline)) float SteadyJump(
      const SteadyControls& controls, bool wraps) {
    const float before = BeforeReset(
        wraps ? 1.0f : 0.5f, controls.shape, controls.offset);
    const float after = AfterReset(
        wraps ? 0.0f : 0.5f, controls.shape, controls.mode);
    return after - before;
  }

  // One block with every control held.
  __attribute__((noinline)) void RenderSteady(
      const SteadyControls& controls, float* out, size_t size) {
    const float cycle = kCycle;
    const float half = 0.5f * kCycle;
    const float quarter = 0.25f * kCycle;
    const float f0 = controls.f0 * cycle;
    const float f1 = controls.f1 * cycle;
    const float offset = controls.offset;
    const float shift = controls.phase_shift * cycle;
    const float shape = controls.shape;
    // The factor of one half in the ramp is applied to the contour instead,
    // with twice the offset. Both shape ranges then share one expression.
    const float offset_2 = offset * 2.0f;
    const bool shape_low = shape < 0.5f;
    const float ramp_gain = shape_low ? shape * 2.0f : 1.0f;
    const float contour_shift = shape_low ? quarter : shape * half;
    const float contour_base = shape_low ? 1.0f : 0.0f;
    const float contour_gain = shape_low ? shape : 0.5f;
    const float contour_offset = shape_low ? 0.5f : 0.0f;

    float carrier = carrier_phase_ * cycle;
    // Half the discontinuity phase, so that it advances by f0.
    float ramp = discontinuity_phase_ * half;
    float formant = formant_phase_ * cycle;
    float next_sample = next_sample_;

    const auto sample = [&]() __attribute__((always_inline)) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      float ramp_down = 1.0f + SampleScaled(ramp + quarter);
      const float body = offset + SampleScaled(formant + shift);
      if (carrier >= half) ramp_down *= ramp_gain;
      float contour = SampleScaled(carrier + contour_shift) - contour_base;
      contour = contour_offset + contour * contour_gain;
      return (ramp_down * body - offset_2) * contour;
    };

#if PLAITS_Z_KERNELS
    float* const end = out + size;
    ZConstants k = { end, fm1_sine_pairs, f0, f1, half, quarter, cycle, shift,
        offset, 1.0f, offset_2, contour_gain, contour_offset, ramp_gain,
        contour_shift, contour_base, cycle };
    do {
#pragma clang fp reassociate(off)
      const bool late = carrier >= half;
      if (shape_low && !late && carrier == ramp) {
        R3_z0(k.origin(), ramp, formant, next_sample, out);
        carrier = ramp;
        if (ramp < half) break;
      } else {
        k.climit = late ? cycle : half;
        k.rgain = late ? ramp_gain : 1.0f;
        R3_z1(k.origin(), ramp, carrier, formant, next_sample, out);
        if (ramp < half && carrier < k.climit) break;
      }
      float tail = 0.0f;
      if (ramp >= half) {
        ramp -= half;
        const float reset_time = ramp / f0;
        const float discontinuity = SteadyJump(controls, carrier >= cycle);
        out[-1] += discontinuity * stmlib::ThisBlepSample(reset_time);
        tail = discontinuity * stmlib::NextBlepSample(reset_time);
        formant = reset_time * f1;
        if (carrier > cycle) carrier = ramp;
      } else {
        formant += f1;
        if (formant >= cycle) formant -= cycle;
      }
      if (carrier >= cycle) carrier -= cycle;
      next_sample = tail + sample();
    } while (out != end);
#else
    while (size--) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      ramp += f0;
      carrier += f0;
      if (__builtin_expect(ramp >= half, 0)) {
        ramp -= half;
        const float reset_time = ramp / f0;
        const bool wraps = carrier >= cycle;
        const float discontinuity = SteadyJump(controls, wraps);
        *out++ = next_sample +
            discontinuity * stmlib::ThisBlepSample(reset_time);
        const float tail =
            discontinuity * stmlib::NextBlepSample(reset_time);
        formant = reset_time * f1;
        if (carrier > cycle) carrier = ramp;
        if (carrier >= cycle) carrier -= cycle;
        next_sample = tail + sample();
      } else {
        formant += f1;
        if (__builtin_expect(formant >= cycle, 0)) formant -= cycle;
        *out++ = next_sample;
        if (__builtin_expect(carrier >= cycle, 0)) carrier -= cycle;
        next_sample = sample();
      }
    }
#endif

    carrier_phase_ = carrier * (1.0f / kCycle);
    discontinuity_phase_ = ramp * (2.0f / kCycle);
    formant_phase_ = formant * (1.0f / kCycle);
    next_sample_ = next_sample;
  }

  __attribute__((always_inline)) static float Z(
      float c, float d, float f, float shape, float mode) {
    float ramp_down = 0.5f * (1.0f + SamplePhase<false>(0.5f * d + 0.25f));
    
    float offset;
    float phase_shift;
    if (__builtin_expect(mode < 0.333f, 0)) {
      offset = 1.0f;
      phase_shift = 0.25f + mode * 1.50f;
    } else if (__builtin_expect(mode < 0.666f, 1)) {
      phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
      offset = -SamplePhase<false>(phase_shift);
    } else {
      phase_shift = 0.7495f - (mode - 0.33f) * 0.75f;
      offset = 0.001f;
    }
    
    float discontinuity = SamplePhase<true>(f + phase_shift);
    float contour;
    if (__builtin_expect(shape < 0.5f, 1)) {
      shape *= 2.0f;
      if (c >= 0.5f) {
        ramp_down *= shape;
      }
      contour = 1.0f + (SamplePhase<true>(c + 0.25f) - 1.0f) * shape;
    } else {
      contour = SamplePhase<true>(c + shape * 0.5f);
    }
    return (ramp_down * (offset + discontinuity) - offset) * contour;
  }

  static inline float Offset(float mode) {
    if (mode < 0.333f) return 1.0f;
    if (mode >= 0.666f) return 0.001f;
    return -SamplePhase<false>(0.7495f - (mode - 0.33f) * 0.75f);
  }

  // Resets are rare. Share one copy of their evaluation.
  PLAITS_COMPACT static __attribute__((noinline)) float AfterReset(
      float c, float shape, float mode) {
    return Z(c, 0.0f, 0.0f, shape, mode);
  }

  static inline float BeforeReset(float c, float shape, float offset) {
    // The ramp has reached zero at phase 1, so the formant drops out.
    // The carrier is at 0.5 or 1.0. Below half shape the contour sine
    // is therefore exactly -1 or +1, respectively.
    const float contour = shape < 0.5f
        ? (c < 1.0f ? 1.0f - 4.0f * shape : 1.0f)
        : SamplePhase<true>(c + shape * 0.5f);
    return -offset * contour;
  }

  // Oscillator state.
  float carrier_phase_;
  float discontinuity_phase_;
  float formant_phase_;
  float next_sample_;

  // For interpolation of parameters.
  float carrier_frequency_;
  float formant_frequency_;
  float carrier_shape_;
  float mode_;
  
  DISALLOW_COPY_AND_ASSIGN(ZOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_Z_OSCILLATOR_H_
