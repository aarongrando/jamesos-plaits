// Copyright 2021 Emilie Gillet.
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
// Virtual analog with VCF.

/* Limit the forced-inline helper to this translation unit and only when the
 * VCF RAM placement experiment is enabled. The oscillator specialization
 * emitted below must not call the XIP copy of ParameterInterpolator's size
 * constructor. */
#ifndef FM1_PLAITS_VCF_RENDER_RAM
#define FM1_PLAITS_VCF_RENDER_RAM 1
#endif
#if FM1_PLAITS_VCF_RENDER_RAM
#define FM1_PLAITS_VCF_TU 1
#endif

#include "plaits/dsp/engine2/virtual_analog_vcf_engine.h"

#include <algorithm>

#include "stmlib/dsp/parameter_interpolator.h"

#undef FM1_PLAITS_VCF_TU


using namespace std;

namespace plaits {

using namespace std;
using namespace stmlib;

#if FM1_PLAITS_VCF_RENDER_RAM
/* This is the only oscillator template mode moved with the VCF. The matching
 * extern-template declaration in variable_shape_oscillator.h prevents other
 * translation units from emitting an XIP duplicate. */
template FM1_PLAITS_VCF_RAM_CODE
void VariableShapeOscillator::Render<false, false, false>(
    float master_frequency,
    float frequency,
    float pw,
    float waveshape,
    float phase_modulation_amount,
    float* out,
    size_t size);
#endif

/* stmlib::PositiveReciprocal with forced inlining: the filter coefficient
 * setup below runs in the relocated render, which cannot call the XIP copy. */
static __attribute__((always_inline)) inline float VcfReciprocal(float x) {
  return 1.0f / x;
}

/* stmlib::SoftClip without branches. SoftLimit(+-3) is exactly +-1 in float
 * (3 * 36 and 27 + 9 * 9 are both 108), so clamping the argument first gives
 * the same values as the two range tests. */
static __attribute__((always_inline)) inline float VcfSoftClip(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  x = FiniteClamp(x, -3.0f, 3.0f);
#else
  x = __builtin_fminf(__builtin_fmaxf(x, -3.0f), 3.0f);
#endif
  return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogVCFEngine::Init(BufferAllocator* allocator) {
  oscillator_.Init();
  sub_oscillator_.Init();
  
  for (int i = 0; i < 2; ++i) {
    stage_[i].state_1 = stage_[i].state_2 = 0.0f;
  }
  
  previous_sub_gain_ = 0.0f;
  previous_cutoff_ = 0.0f;
  previous_stage2_gain_ = 0.0f;
  previous_q_ = 0.0f;
  previous_gain_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogVCFEngine::Reset() {
  
}

#if FM1_PLAITS_VCF_RENDER_RAM
FM1_PLAITS_VCF_RAM_CODE
#endif
void VirtualAnalogVCFEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  // VA Oscillator (saw or PW square) + sub
  const float f0 = NoteToFrequency(parameters.note);

  float shape = (parameters.morph - 0.25f) * 2.0f + 0.5f;
  shape = FiniteClamp(shape, 0.5f, 1.0f);

  float pw = (parameters.morph - 0.5f) * 2.0f + 0.5f;
  if (parameters.morph > 0.75f) {
    pw = 2.5f - parameters.morph * 2.0f;
  }
  pw = FiniteClamp(pw, 0.5f, 0.98f);
  
  float sub_gain = FiniteMax(
      __builtin_fabsf(parameters.morph - 0.5f) - 0.3f, 0.0f) * 5.0f;

#if   FM1_PLAITS_VCF_RENDER_RAM
  /* Avoid an outlined convenience overload in XIP calling back into the
   * explicitly relocated template body. These arguments are the exact
   * expansion of the two convenience overloads above. */
  oscillator_.Render<false, false, false>(
      0.0f, f0, pw, shape, 0.0f, out, size);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The fast sub oscillator lives in XIP, outside the RAM code call range.
  auto sub = &VariableShapeOscillator::TryVcfSub;
  __asm__ volatile("" : "+r"(sub));
  if (size != 12 || !sub(&sub_oscillator_, f0 * 0.501f, aux))
#endif
  {
    sub_oscillator_.Render<false, false, false>(
        0.0f, f0 * 0.501f, 0.5f, 1.0f, 0.0f, aux, size);
  }
#else
  oscillator_.Render(f0, pw, shape, out, size);
  sub_oscillator_.Render(f0 * 0.501f, 0.5f, 1.0f, aux, size);
#endif
  
  const float cutoff = f0 * SemitonesToRatio(
      (parameters.timbre - 0.2f) * 120.0f);

  float stage2_gain = 1.0f - (parameters.harmonics - 0.4f) * 4.0f;
  stage2_gain = FiniteClamp(stage2_gain, 0.0f, 1.0f);
  
  const float resonance = 2.667f * \
      FiniteMax(
          __builtin_fabsf(parameters.harmonics - 0.5f) - 0.125f, 0.0f);
  const float resonance_sqr = resonance * resonance;
  const float q = resonance_sqr * resonance_sqr * 48.0f;
  float gain = (parameters.harmonics - 0.7f) + 0.85f;
  gain = FiniteClamp(gain, 0.7f - resonance_sqr * 0.3f, 1.0f);

  ParameterInterpolator sub_gain_modulation(
      &previous_sub_gain_, sub_gain, size);
  ParameterInterpolator cutoff_modulation(
      &previous_cutoff_, cutoff, size);
  ParameterInterpolator stage2_gain_modulation(
      &previous_stage2_gain_, stage2_gain, size);
  ParameterInterpolator q_modulation(
      &previous_q_, q, size);
  ParameterInterpolator gain_modulation(&previous_gain_, gain, size);
  
  // A ramp whose first rounded addition stays at its stored value will
  // produce that value throughout the block. Use each first update
  // even for a stationary ramp so a zero keeps the sign of that update.
  const bool held_filter =
      cutoff_modulation.subsample(1.0f) == previous_cutoff_ &&
      q_modulation.subsample(1.0f) == previous_q_ &&
      gain_modulation.subsample(1.0f) == previous_gain_ &&
      sub_gain_modulation.subsample(1.0f) == previous_sub_gain_ &&
      stage2_gain_modulation.subsample(1.0f) == previous_stage2_gain_;

  // Both stages use the same cutoff. Only integrator states persist.
  float g0 = 0.0f, r0 = 0.0f, h0 = 0.0f;
  float r1 = 0.0f, h1 = 0.0f;
  float s0_1 = stage_[0].state_1, s0_2 = stage_[0].state_2;
  float s1_1 = stage_[1].state_1, s1_2 = stage_[1].state_2;

  const auto prepare = [&]() __attribute__((always_inline)) {
    const float cutoff = FiniteMin(cutoff_modulation.Next(), 0.25f);
    const float q = q_modulation.Next();
    g0 = OnePole::tan<FREQUENCY_FAST>(cutoff);
    r0 = VcfReciprocal(0.5f + q);
    h0 = VcfReciprocal(1.0f + r0 * g0 + g0 * g0);
    r1 = VcfReciprocal(0.5f + 0.025f * q);
    h1 = VcfReciprocal(1.0f + r1 * g0 + g0 * g0);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Finish both stages' coefficients before mixing the sample.
    __asm__("" : "+r"(h0), "+r"(h1), "+r"(r0), "+r"(r1), "+r"(g0));
#endif
  };
  const auto process = [&](size_t i, float gain, float sub_gain,
                           float stage2_gain) __attribute__((always_inline)) {
    const float input = VcfSoftClip((out[i] + aux[i] * sub_gain) * gain);

    float lp, hp, bp;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Freeze the R3 grouping of both feedback sums and the second stage's
    // combined integrator gain across the two loop specializations.
    {
#pragma clang fp reassociate(off)
      hp = (input + (-(r0 + g0) * s0_1 - s0_2)) * h0;
    }
#else
    hp = (input - r0 * s0_1 - g0 * s0_1 - s0_2) * h0;
#endif
    bp = g0 * hp + s0_1;
    s0_1 = g0 * hp + bp;
    lp = g0 * bp + s0_2;
    s0_2 = g0 * bp + lp;

    lp = VcfSoftClip(lp * gain);
    float bp1, lp1;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    {
#pragma clang fp reassociate(off)
      const float step = (lp + (-(r1 + g0) * s1_1 - s1_2)) * (g0 * h1);
      bp1 = step + s1_1;
      s1_1 = step + bp1;
    }
#else
    float hp1;
    hp1 = (lp - r1 * s1_1 - g0 * s1_1 - s1_2) * h1;
    bp1 = g0 * hp1 + s1_1;
    s1_1 = g0 * hp1 + bp1;
#endif
    lp1 = g0 * bp1 + s1_2;
    s1_2 = g0 * bp1 + lp1;
    lp += stage2_gain * (VcfSoftClip(lp1) - lp);

    out[i] = lp;
    aux[i] = VcfSoftClip(hp * gain);
  };
  if (held_filter && size) {
    prepare();
    const float gain = gain_modulation.Next();
    const float sub_gain = sub_gain_modulation.Next();
    const float stage2_gain = stage2_gain_modulation.Next();
    for (size_t i = 0; i < size; ++i) process(i, gain, sub_gain, stage2_gain);
  } else {
    for (size_t i = 0; i < size; ++i) {
      prepare();
      process(i, gain_modulation.Next(), sub_gain_modulation.Next(),
              stage2_gain_modulation.Next());
    }
  }

  stage_[0].state_1 = s0_1; stage_[0].state_2 = s0_2;
  stage_[1].state_1 = s1_1; stage_[1].state_2 = s1_2;
}

}  // namespace plaits
