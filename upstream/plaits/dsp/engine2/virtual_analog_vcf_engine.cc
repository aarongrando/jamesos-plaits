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

#ifndef PLAITS_VCF_OSCILLATOR_CONSTANT_HOIST
#define PLAITS_VCF_OSCILLATOR_CONSTANT_HOIST 0
#endif

using namespace std;

namespace plaits {

using namespace std;
using namespace stmlib;

#if FM1_PLAITS_VCF_RENDER_RAM
#define FM1_VCF_MIN(a, b) VcfRamMinLikeStd((a), (b))
#define FM1_VCF_MAX(a, b) VcfRamMaxLikeStd((a), (b))
#else
#define FM1_VCF_MIN(a, b) min((a), (b))
#define FM1_VCF_MAX(a, b) max((a), (b))
#endif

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
#if STMLIB_FAST_POSITIVE_RECIPROCAL
  uint32_t input_bits;
  __builtin_memcpy(&input_bits, &x, sizeof(input_bits));
  if (input_bits >= 0x33800000u && input_bits <= 0x4b800000u) {
    uint32_t reciprocal_bits = 0x7ef311c3u - input_bits;
    float reciprocal;
    __builtin_memcpy(&reciprocal, &reciprocal_bits, sizeof(reciprocal));
    reciprocal *= 2.0f - x * reciprocal;
#if STMLIB_FAST_POSITIVE_RECIPROCAL_NEWTON_STEPS == 2
    reciprocal *= 2.0f - x * reciprocal;
#endif
    return reciprocal;
  }
#endif
  return 1.0f / x;
}

/* stmlib::SoftClip without branches. SoftLimit(+-3) is exactly +-1 in float
 * (3 * 36 and 27 + 9 * 9 are both 108), so clamping the argument first gives
 * the same values as the two range tests. */
static __attribute__((always_inline)) inline float VcfSoftClip(float x) {
  x = __builtin_fminf(__builtin_fmaxf(x, -3.0f), 3.0f);
  return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogVCFEngine::Init(BufferAllocator* allocator) {
  oscillator_.Init();
  sub_oscillator_.Init();
  
  // Coefficients are always prepared on the first frame of a block.
  for (int i = 0; i < 2; ++i) {
    stage_[i].g = stage_[i].r = stage_[i].h = 0.0f;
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
  CONSTRAIN(shape, 0.5f, 1.0f);

  float pw = (parameters.morph - 0.5f) * 2.0f + 0.5f;
  if (parameters.morph > 0.75f) {
    pw = 2.5f - parameters.morph * 2.0f;
  }
  CONSTRAIN(pw, 0.5f, 0.98f);
  
  float sub_gain = FM1_VCF_MAX(
      __builtin_fabsf(parameters.morph - 0.5f) - 0.3f, 0.0f) * 5.0f;

#if PLAITS_VCF_OSCILLATOR_CONSTANT_HOIST
  oscillator_.Render<false, false, true>(
      0.0f, f0, pw, shape, 0.0f, out, size);
  sub_oscillator_.Render<false, false, true>(
      0.0f, f0 * 0.501f, 0.5f, 1.0f, 0.0f, aux, size);
#elif FM1_PLAITS_VCF_RENDER_RAM
  /* Avoid an outlined convenience overload in XIP calling back into the
   * explicitly relocated template body. These arguments are the exact
   * expansion of the two convenience overloads above. */
  oscillator_.Render<false, false, false>(
      0.0f, f0, pw, shape, 0.0f, out, size);
  sub_oscillator_.Render<false, false, false>(
      0.0f, f0 * 0.501f, 0.5f, 1.0f, 0.0f, aux, size);
#else
  oscillator_.Render(f0, pw, shape, out, size);
  sub_oscillator_.Render(f0 * 0.501f, 0.5f, 1.0f, aux, size);
#endif
  
  const float cutoff = f0 * SemitonesToRatio(
      (parameters.timbre - 0.2f) * 120.0f);

  float stage2_gain = 1.0f - (parameters.harmonics - 0.4f) * 4.0f;
  CONSTRAIN(stage2_gain, 0.0f, 1.0f);
  
  const float resonance = 2.667f * \
      FM1_VCF_MAX(
          __builtin_fabsf(parameters.harmonics - 0.5f) - 0.125f, 0.0f);
  const float resonance_sqr = resonance * resonance;
  const float q = resonance_sqr * resonance_sqr * 48.0f;
  float gain = (parameters.harmonics - 0.7f) + 0.85f;
  CONSTRAIN(gain, 0.7f - resonance_sqr * 0.3f, 1.0f);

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
  // produce that value throughout the block. Both filters then retain
  // the coefficients prepared on its first frame.
  const bool held_filter =
      cutoff_modulation.subsample(1.0f) == previous_cutoff_ &&
      q_modulation.subsample(1.0f) == previous_q_;
  const size_t coefficient_frames = held_filter ? 1 : size;

  if (held_filter && size != 0) {
    float g0, r0, h0, g1, r1, h1;
    float s0_1 = stage_[0].state_1, s0_2 = stage_[0].state_2;
    float s1_1 = stage_[1].state_1, s1_2 = stage_[1].state_2;
    // Coefficients are fixed for the block. Split it into two passes so each
    // keeps its few live values in registers: stage 1 (input clip, first SVF,
    // highpass output) then stage 2 (second clip, second SVF, blend). The
    // per-sample arithmetic is unchanged; the lowpass of stage 1 goes through
    // out[] between the passes.
    {
      const float cutoff = FM1_VCF_MIN(cutoff_modulation.Next(), 0.25f);
      const float q = q_modulation.Next();
      g0 = OnePole::tan<FREQUENCY_FAST>(cutoff);
      r0 = VcfReciprocal(0.5f + q);
      h0 = VcfReciprocal(1.0f + r0 * g0 + g0 * g0);
      g1 = g0;
      r1 = VcfReciprocal(0.5f + 0.025f * q);
      h1 = VcfReciprocal(1.0f + r1 * g1 + g1 * g1);
    }
    ParameterInterpolator pass2_gain_modulation = gain_modulation;
    for (size_t i = 0; i < size; ++i) {
      const float gain = gain_modulation.Next();
      const float input = VcfSoftClip(
          (out[i] + aux[i] * sub_gain_modulation.Next()) * gain);
      float lp, hp, bp;
      hp = (input - r0 * s0_1 - g0 * s0_1 - s0_2) * h0;
      bp = g0 * hp + s0_1;
      s0_1 = g0 * hp + bp;
      lp = g0 * bp + s0_2;
      s0_2 = g0 * bp + lp;
      out[i] = lp;
      aux[i] = VcfSoftClip(hp * gain);
    }
    for (size_t i = 0; i < size; ++i) {
      const float stage2_gain = stage2_gain_modulation.Next();
      const float gain = pass2_gain_modulation.Next();
      float lp = VcfSoftClip(out[i] * gain);
      float hp1, bp1, lp1;
      hp1 = (lp - r1 * s1_1 - g1 * s1_1 - s1_2) * h1;
      bp1 = g1 * hp1 + s1_1;
      s1_1 = g1 * hp1 + bp1;
      lp1 = g1 * bp1 + s1_2;
      s1_2 = g1 * bp1 + lp1;
      lp += stage2_gain * (VcfSoftClip(lp1) - lp);
      out[i] = lp;
    }

    stage_[0].g = g0; stage_[0].r = r0; stage_[0].h = h0;
    stage_[1].g = g1; stage_[1].r = r1; stage_[1].h = h1;
    stage_[0].state_1 = s0_1; stage_[0].state_2 = s0_2;
    stage_[1].state_1 = s1_1; stage_[1].state_2 = s1_2;
  } else {
    // Moving cutoff or resonance: per-sample coefficients. This loop is out of
    // line in ordinary flash code; it is reached through a pointer the
    // compiler cannot see through, because the relocated render cannot reach
    // flash with a direct call.
    FusedArgs args = {out, aux, size, coefficient_frames, &sub_gain_modulation,
                      &cutoff_modulation, &stage2_gain_modulation,
                      &q_modulation, &gain_modulation};
    void (*fused)(VirtualAnalogVCFEngine*, FusedArgs*) = &RenderFused;
    __asm__ volatile("" : "+r"(fused));
    fused(this, &args);
  }
}

__attribute__((noinline)) void VirtualAnalogVCFEngine::RenderFused(
    VirtualAnalogVCFEngine* self, FusedArgs* args) {
  float* out = args->out;
  float* aux = args->aux;
  const size_t size = args->size;
  const size_t coefficient_frames = args->coefficient_frames;
  ParameterInterpolator& sub_gain_modulation = *args->sub_gain;
  ParameterInterpolator& cutoff_modulation = *args->cutoff;
  ParameterInterpolator& stage2_gain_modulation = *args->stage2_gain;
  ParameterInterpolator& q_modulation = *args->q;
  ParameterInterpolator& gain_modulation = *args->gain;
  Stage* stage_ = self->stage_;
  float g0 = stage_[0].g, r0 = stage_[0].r, h0 = stage_[0].h;
  float g1 = stage_[1].g, r1 = stage_[1].r, h1 = stage_[1].h;
  float s0_1 = stage_[0].state_1, s0_2 = stage_[0].state_2;
  float s1_1 = stage_[1].state_1, s1_2 = stage_[1].state_2;

  for (size_t i = 0; i < size; ++i) {
    if (i < coefficient_frames) {
      const float cutoff = FM1_VCF_MIN(cutoff_modulation.Next(), 0.25f);
      const float q = q_modulation.Next();
      g0 = OnePole::tan<FREQUENCY_FAST>(cutoff);
      r0 = VcfReciprocal(0.5f + q);
      h0 = VcfReciprocal(1.0f + r0 * g0 + g0 * g0);
      g1 = g0;
      r1 = VcfReciprocal(0.5f + 0.025f * q);
      h1 = VcfReciprocal(1.0f + r1 * g1 + g1 * g1);
    }
    const float stage2_gain = stage2_gain_modulation.Next();
    const float gain = gain_modulation.Next();
    const float input = VcfSoftClip(
        (out[i] + aux[i] * sub_gain_modulation.Next()) * gain);

    float lp, hp, bp;
    hp = (input - r0 * s0_1 - g0 * s0_1 - s0_2) * h0;
    bp = g0 * hp + s0_1;
    s0_1 = g0 * hp + bp;
    lp = g0 * bp + s0_2;
    s0_2 = g0 * bp + lp;

    lp = VcfSoftClip(lp * gain);
    float hp1, bp1, lp1;
    hp1 = (lp - r1 * s1_1 - g1 * s1_1 - s1_2) * h1;
    bp1 = g1 * hp1 + s1_1;
    s1_1 = g1 * hp1 + bp1;
    lp1 = g1 * bp1 + s1_2;
    s1_2 = g1 * bp1 + lp1;
    lp += stage2_gain * (VcfSoftClip(lp1) - lp);

    out[i] = lp;
    aux[i] = VcfSoftClip(hp * gain);
  }

  stage_[0].g = g0; stage_[0].r = r0; stage_[0].h = h0;
  stage_[1].g = g1; stage_[1].r = r1; stage_[1].h = h1;
  stage_[0].state_1 = s0_1; stage_[0].state_2 = s0_2;
  stage_[1].state_1 = s1_1; stage_[1].state_2 = s1_2;
}

#undef FM1_VCF_MIN
#undef FM1_VCF_MAX

}  // namespace plaits
