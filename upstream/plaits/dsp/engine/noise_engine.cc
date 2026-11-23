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
// Clocked noise processed by a multimode filter.

#include "plaits/dsp/engine/noise_engine.h"

#include "stmlib/dsp/parameter_interpolator.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void NoiseEngine::Init(BufferAllocator* allocator) {
  clocked_noise_[0].Init();
  clocked_noise_[1].Init();
  lp_hp_filter_.Init();
  bp_filter_.Init();

  lp_hp_state_1_ = lp_hp_state_2_ = 0.0f;
  bp_state_1_ = bp_state_2_ = 0.0f;

  previous_f0_ = 0.0f;
  previous_f1_ = 0.0f;
  previous_q_ = 0.0f;
  previous_mode_ = 0.0f;

  temp_buffer_ = allocator->Allocate<float>(kMaxBlockSize);
}

PLAITS_COLD_INIT_ATTR void NoiseEngine::Reset() {
  
}

void NoiseEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
#if FM1_PLAITS_TRIGGER_ALWAYS_PATCHED
  const bool trigger_unpatched = false;  // Unreachable here; see plaits_config.h.
#else
  const bool trigger_unpatched = parameters.trigger & TRIGGER_UNPATCHED;
#endif
  const float f0 = NoteToFrequency(parameters.note);
  const float f1 = NoteToFrequency(
      parameters.note + parameters.harmonics * 48.0f - 24.0f);
  const float clock_lowest_note = trigger_unpatched
      ? 0.0f
      : -24.0f;
  const float clock_f = NoteToFrequency(
      parameters.timbre * (128.0f - clock_lowest_note) + clock_lowest_note);
  const float q = 0.5f * SemitonesToRatio(parameters.morph * 120.0f);
  const bool sync = parameters.trigger & TRIGGER_RISING_EDGE;
  clocked_noise_[0].Render(sync, clock_f, aux, size);
  clocked_noise_[1].Render(sync, clock_f * f1 / f0, temp_buffer_, size);
  
  ParameterInterpolator f0_modulation(&previous_f0_, f0, size);
  ParameterInterpolator f1_modulation(&previous_f1_, f1, size);
  ParameterInterpolator q_modulation(&previous_q_, q, size);
  // The mode interpolator, written out (same arithmetic as
  // ParameterInterpolator) so its increment can be tested.
  const float mode_target = parameters.harmonics;
  float mode_value = previous_mode_;
  const float mode_increment =
      (mode_target - previous_mode_) / static_cast<float>(size);

  // Filter integrators live in locals for the block: the float member state
  // would be reloaded and stored every sample because the buffers may alias it.
  float lp_hp_1 = lp_hp_state_1_, lp_hp_2 = lp_hp_state_2_;
  float bp_1 = bp_state_1_, bp_2 = bp_state_2_;

  // One TPT state-variable step. Products shared between the integrator
  // updates (g * hp, g * bp) are formed once.
  struct Step {
    float hp, bp, lp;
  };
  auto svf_step = [](float in, float g, float rg, float h, float* s1,
                     float* s2) {
    Step r;
    r.hp = (in - rg * *s1 - *s2) * h;
    const float g_hp = g * r.hp;
    r.bp = g_hp + *s1;
    *s1 = g_hp + r.bp;
    const float g_bp = g * r.bp;
    r.lp = g_bp + *s2;
    *s2 = g_bp + r.lp;
    return r;
  };

  // A rounded interpolation step can leave a value stationary even if the
  // target is a few ulps away. Once an addition stalls it will keep stalling.
  const float first_f0 = f0_modulation.subsample(1.0f);
  const float first_f1 = f1_modulation.subsample(1.0f);
  const float first_q = q_modulation.subsample(1.0f);
  if (size && first_f0 == previous_f0_ && first_f1 == previous_f1_ &&
      first_q == previous_q_) {
    const float gain = 1.0f / Sqrt((0.5f + first_q) * 40.0f * first_f0);
    lp_hp_filter_.set_f_q<FREQUENCY_ACCURATE>(first_f0, first_q);
    bp_filter_.set_f_q<FREQUENCY_ACCURATE>(first_f1, first_q);
    const float g0 = lp_hp_filter_.g();
    const float rg0 = lp_hp_filter_.r() + g0;
    const float h0 = lp_hp_filter_.h();
    const float g1 = bp_filter_.g();
    const float rg1 = bp_filter_.r() + g1;
    const float h1 = bp_filter_.h();
    // Two passes keep each loop's live values within the register file:
    // pass 1 runs the shared-coefficient filter (output and its band-pass),
    // pass 2 adds the second band-pass. Same per-sample values as one loop.
    float* a = aux;
    float* o = out;
    size_t n = size;
    if (mode_increment == 0.0f) {
      // Mode held: every sample sees the same value, so its three gains are
      // computed once.
      mode_value += mode_increment;
      const float hp_gain = std::min(-mode_value * 2.0f + 1.0f, 0.0f);
      const float bp_gain = 1.0f - 2.0f * __builtin_fabsf(mode_value - 0.5f);
      const float lp_gain = std::max(1.0f - mode_value * 2.0f, 0.0f);
      while (n--) {
        const Step s = svf_step(*a * gain, g0, rg0, h0, &lp_hp_1, &lp_hp_2);
        *o++ = hp_gain * s.hp + bp_gain * s.bp + lp_gain * s.lp;
        *a++ = s.bp;
      }
    } else {
      while (n--) {
        mode_value += mode_increment;
        const float hp_gain = std::min(-mode_value * 2.0f + 1.0f, 0.0f);
        const float bp_gain = 1.0f - 2.0f * __builtin_fabsf(mode_value - 0.5f);
        const float lp_gain = std::max(1.0f - mode_value * 2.0f, 0.0f);
        const Step s = svf_step(*a * gain, g0, rg0, h0, &lp_hp_1, &lp_hp_2);
        *o++ = hp_gain * s.hp + bp_gain * s.bp + lp_gain * s.lp;
        *a++ = s.bp;
      }
    }
    a = aux;
    const float* in_2 = temp_buffer_;
    n = size;
    while (n--) {
      const Step s = svf_step(*in_2++ * gain, g1, rg1, h1, &bp_1, &bp_2);
      *a = *a + s.bp;
      ++a;
    }
  } else {
    const float* in_2 = temp_buffer_;
    while (size--) {
      const float f0 = f0_modulation.Next();
      const float f1 = f1_modulation.Next();
      const float q = q_modulation.Next();
      const float gain = 1.0f / Sqrt((0.5f + q) * 40.0f * f0);
      lp_hp_filter_.set_f_q<FREQUENCY_ACCURATE>(f0, q);
      bp_filter_.set_f_q<FREQUENCY_ACCURATE>(f1, q);
      mode_value += mode_increment;
      const float hp_gain = std::min(-mode_value * 2.0f + 1.0f, 0.0f);
      const float bp_gain = 1.0f - 2.0f * __builtin_fabsf(mode_value - 0.5f);
      const float lp_gain = std::max(1.0f - mode_value * 2.0f, 0.0f);
      const float g0 = lp_hp_filter_.g();
      const Step s = svf_step(*aux * gain, g0, lp_hp_filter_.r() + g0,
                              lp_hp_filter_.h(), &lp_hp_1, &lp_hp_2);
      *out++ = hp_gain * s.hp + bp_gain * s.bp + lp_gain * s.lp;
      const float g1 = bp_filter_.g();
      const Step t = svf_step(*in_2++ * gain, g1, bp_filter_.r() + g1,
                              bp_filter_.h(), &bp_1, &bp_2);
      *aux++ = s.bp + t.bp;
    }
  }
  previous_mode_ = mode_value;
  lp_hp_state_1_ = lp_hp_1;
  lp_hp_state_2_ = lp_hp_2;
  bp_state_1_ = bp_1;
  bp_state_2_ = bp_2;
}

}  // namespace plaits
