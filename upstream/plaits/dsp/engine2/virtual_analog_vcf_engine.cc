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
  steady = true;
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

// Coefficients of both filter stages, which share one cutoff.
static __attribute__((always_inline)) inline void SetCoefficients(
    float cutoff, float q, VirtualAnalogVCFEngine::Coefficients* c) {
  const float g = OnePole::tan<FREQUENCY_FAST>(FiniteMin(cutoff, 0.25f));
  const float r0 = VcfReciprocal(0.5f + q);
  const float r1 = VcfReciprocal(0.5f + 0.025f * q);
  c->g = g;
  c->rg0 = r0 + g;
  c->h0 = VcfReciprocal(1.0f + r0 * g + g * g);
  c->rg1 = r1 + g;
  c->gh1 = g * VcfReciprocal(1.0f + r1 * g + g * g);
}

// The input arrives in out, scaled by the input gain. Only the integrator
// states persist.
template<bool with_aux>
__attribute__((always_inline)) inline void VirtualAnalogVCFEngine::Filter(
    const Coefficients& c, float* out, float* aux, size_t size) {
  const float g = c.g, rg0 = c.rg0, h0 = c.h0, rg1 = c.rg1, gh1 = c.gh1;
  const float gain = c.gain, stage2_gain = c.stage2_gain;
  float s0_1 = stage_[0].state_1, s0_2 = stage_[0].state_2;
  float s1_1 = stage_[1].state_1, s1_2 = stage_[1].state_2;
  float* const end = out + size;
  do {
#if defined(__clang__)
    // Freeze the grouping of both feedback sums.
#pragma clang fp reassociate(off)
#endif
    const float hp = (VcfSoftClip(*out) + (-rg0 * s0_1 - s0_2)) * h0;
    const float step_0 = g * hp;
    const float bp = step_0 + s0_1;
    s0_1 = step_0 + bp;
    const float step_1 = g * bp;
    float lp = step_1 + s0_2;
    s0_2 = step_1 + lp;

    lp = VcfSoftClip(lp * gain);
    const float step_2 = (lp + (-rg1 * s1_1 - s1_2)) * gh1;
    const float bp1 = step_2 + s1_1;
    s1_1 = step_2 + bp1;
    const float step_3 = g * bp1;
    const float lp1 = step_3 + s1_2;
    s1_2 = step_3 + lp1;
    lp += stage2_gain * (VcfSoftClip(lp1) - lp);

    *out++ = lp;
    if (with_aux) *aux++ = VcfSoftClip(hp * gain);
  } while (out != end);
  stage_[0].state_1 = s0_1; stage_[0].state_2 = s0_2;
  stage_[1].state_1 = s1_1; stage_[1].state_2 = s1_2;
}

// Render one oscillator, straight from a held block when it can.
static __attribute__((noinline)) void RenderOscillator(
    VariableShapeOscillator* oscillator, float f, float pw, float shape,
    RunMode mode, float gain, float* temp, float* out, size_t size) {
  if (VariableShapeOscillator::TryHeld<false>(
          oscillator, 0.0f, f, pw, shape, mode, gain, out, size)) {
    return;
  }
  // The moving renderer can live in RAM, out of direct call range.
  void (VariableShapeOscillator::* volatile moving)(
      float, float, float, float, float, float*, size_t) =
          &VariableShapeOscillator::Render<false, false, false>;
  (oscillator->*moving)(0.0f, f, pw, shape, 0.0f, temp, size);
  if (mode == RUN_SKIP) return;
  for (size_t i = 0; i < size; ++i) {
    const float x = temp[i] * gain;
    out[i] = mode == RUN_ADD ? out[i] + x : x;
  }
}

// Render the filter's input. Returns true if the filter holds, with its
// coefficients, or false once a moving block has been filtered as well.
__attribute__((noinline)) bool VirtualAnalogVCFEngine::Prepare(
    VirtualAnalogVCFEngine* self, const EngineParameters& parameters,
    float* out, float* aux, size_t size, Coefficients* c) {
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

  // Leave out the sub oscillator while it stays silent.
  const RunMode sub_mode = sub_gain != 0.0f || self->previous_sub_gain_ != 0.0f
      ? RUN_ADD : RUN_SKIP;

  ParameterInterpolator sub_gain_modulation(
      &self->previous_sub_gain_, sub_gain, size);
  ParameterInterpolator cutoff_modulation(
      &self->previous_cutoff_, cutoff, size);
  ParameterInterpolator stage2_gain_modulation(
      &self->previous_stage2_gain_, stage2_gain, size);
  ParameterInterpolator q_modulation(
      &self->previous_q_, q, size);
  ParameterInterpolator gain_modulation(&self->previous_gain_, gain, size);
  
  // A ramp whose first rounded addition stays at its stored value will
  // produce that value throughout the block.
  const bool held =
      cutoff_modulation.subsample(1.0f) == self->previous_cutoff_ &&
      q_modulation.subsample(1.0f) == self->previous_q_ &&
      gain_modulation.subsample(1.0f) == self->previous_gain_ &&
      sub_gain_modulation.subsample(1.0f) == self->previous_sub_gain_ &&
      stage2_gain_modulation.subsample(1.0f) == self->previous_stage2_gain_;
  float temp[kMaxRunSize];
  if (held) {
    gain = gain_modulation.Next();
    c->gain = gain;
    c->stage2_gain = stage2_gain_modulation.Next();
    SetCoefficients(cutoff_modulation.Next(), q_modulation.Next(), c);
    RenderOscillator(&self->oscillator_, f0, pw, shape, RUN_WRITE, gain, temp,
                     out, size);
    RenderOscillator(&self->sub_oscillator_, f0 * 0.501f, 0.5f, 1.0f, sub_mode,
                     sub_gain_modulation.Next() * gain, temp, out, size);
    return true;
  }
  RenderOscillator(&self->oscillator_, f0, pw, shape, RUN_WRITE, 1.0f, temp,
                   out, size);
  RenderOscillator(&self->sub_oscillator_, f0 * 0.501f, 0.5f, 1.0f, RUN_WRITE,
                   1.0f, temp, aux, size);
  for (size_t i = 0; i < size; ++i) {
    SetCoefficients(cutoff_modulation.Next(), q_modulation.Next(), c);
    c->gain = gain_modulation.Next();
    c->stage2_gain = stage2_gain_modulation.Next();
    out[i] = (out[i] + aux[i] * sub_gain_modulation.Next()) * c->gain;
    self->Filter<true>(*c, out + i, aux + i, 1);
  }
  return false;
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
  // Only the two loops of a held block run from RAM. The rest is in XIP,
  // out of direct call range.
  auto prepare = &VirtualAnalogVCFEngine::Prepare;
#if defined(__clang__)
  __asm__ volatile("" : "+r"(prepare));
#endif
  Coefficients c;
  if (!prepare(this, parameters, out, aux, size, &c)) return;
  if (parameters.skip & ENGINE_SKIP_AUX) {
    Filter<false>(c, out, aux, size);
  } else {
    Filter<true>(c, out, aux, size);
  }
}

}  // namespace plaits
