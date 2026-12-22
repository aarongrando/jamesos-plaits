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
  cached_gain_ = 0.0f;

  lp_hp_state_1_ = lp_hp_state_2_ = 0.0f;
  bp_state_1_ = bp_state_2_ = 0.0f;

  previous_f0_ = 0.0f;
  previous_f1_ = 0.0f;
  previous_q_ = 0.0f;
  previous_mode_ = 0.0f;

  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize);
  steady = true;
}

PLAITS_COLD_INIT_ATTR void NoiseEngine::Reset() {
  
}

void NoiseEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const bool trigger_unpatched = false;  // Unreachable here; see plaits_config.h.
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
  // The two clocks take turns drawing from the random sequence.
  const float clock_f1 = clock_f * f1 / f0;
  for (size_t i = 0; i < size; i += kBlockSize) {
    const size_t n = min(size - i, kBlockSize);
    clocked_noise_[0].Render(sync, clock_f, aux + i, n);
    clocked_noise_[1].Render(sync, clock_f1, temp_buffer_ + i, n);
  }
  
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

  // The low-pass and high-pass gains have opposite sign tests on the
  // same balance, so at most one contributes. Keep the full expression
  // outside the target's no-signed-zeros build.
  auto mix = [](const Step& s, float mode) {
    const float balance = 1.0f - 2.0f * mode;
    const float bp_gain = 1.0f - __builtin_fabsf(balance);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    return bp_gain * s.bp + balance * (balance < 0.0f ? s.hp : s.lp);
#else
    return std::min(balance, 0.0f) * s.hp + bp_gain * s.bp +
        std::max(balance, 0.0f) * s.lp;
#endif
  };

  // A rounded interpolation step can leave a value stationary even if the
  // target is a few ulps away. Once an addition stalls it will keep stalling.
  const float first_f0 = f0_modulation.subsample(1.0f);
  const float first_f1 = f1_modulation.subsample(1.0f);
  const float first_q = q_modulation.subsample(1.0f);
  if (size && first_f0 == previous_f0_ && first_f1 == previous_f1_ &&
      first_q == previous_q_) {
    // A held block keeps the previous f0, f1 and q. The first one
    // computes the coefficients and gain, and a ramp invalidates them.
    // The gain is positive, so zero marks an empty cache.
    if (cached_gain_ == 0.0f) {
      cached_gain_ = 1.0f / Sqrt((0.5f + first_q) * 40.0f * first_f0);
      const float r = PositiveReciprocal(first_q);
      cached_g0_ = OnePole::tan<FREQUENCY_ACCURATE>(first_f0);
      cached_g1_ = OnePole::tan<FREQUENCY_ACCURATE>(first_f1);
      cached_rg0_ = r + cached_g0_;
      cached_rg1_ = r + cached_g1_;
      cached_h0_ = PositiveReciprocal(
          1.0f + r * cached_g0_ + cached_g0_ * cached_g0_);
      cached_h1_ = PositiveReciprocal(
          1.0f + r * cached_g1_ + cached_g1_ * cached_g1_);
    }
    const float gain = cached_gain_;
    const float g0 = cached_g0_;
    const float rg0 = cached_rg0_;
    const float h0 = cached_h0_;
    const float g1 = cached_g1_;
    const float rg1 = cached_rg1_;
    const float h1 = cached_h1_;
    // Two passes keep each loop's live values within the register file:
    // pass 1 runs the shared-coefficient filter (output and its band-pass),
    // pass 2 adds the second band-pass. Same per-sample values as one loop.
    float* a = aux;
    float* o = out;
    size_t n = size;
    if (mode_increment == 0.0f) {
      // Constant gains let the filter and the mix share products.
      mode_value += mode_increment;
      const float balance = 1.0f - 2.0f * mode_value;
      const float hp_gain = std::min(balance, 0.0f);
      const float bp_gain = 1.0f - __builtin_fabsf(balance);
      const float lp_gain = std::max(balance, 0.0f);
      while (n--) {
        const Step s = svf_step(*a * gain, g0, rg0, h0, &lp_hp_1, &lp_hp_2);
        *o++ = hp_gain * s.hp + bp_gain * s.bp + lp_gain * s.lp;
        *a++ = s.bp;
      }
    } else {
      while (n--) {
        mode_value += mode_increment;
        const Step s = svf_step(*a * gain, g0, rg0, h0, &lp_hp_1, &lp_hp_2);
        *o++ = mix(s, mode_value);
        *a++ = s.bp;
      }
    }
    a = aux;
    const float* in_2 = temp_buffer_;
    n = size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(2)
#endif
    while (n--) {
      const Step s = svf_step(*in_2++ * gain, g1, rg1, h1, &bp_1, &bp_2);
      *a = *a + s.bp;
      ++a;
    }
  } else {
    cached_gain_ = 0.0f;
    const float* in_2 = temp_buffer_;
    while (size--) {
      const float f0 = f0_modulation.Next();
      const float f1 = f1_modulation.Next();
      const float q = q_modulation.Next();
      const float gain = 1.0f / SqrtInline((0.5f + q) * 40.0f * f0);
      // Ramping values seldom hit the coefficient cache. Share the
      // damping term and form both sets of coefficients in registers.
      const float r = PositiveReciprocal(q);
      const float g0 = OnePole::tan<FREQUENCY_ACCURATE>(f0);
      const float g1 = OnePole::tan<FREQUENCY_ACCURATE>(f1);
      float h0 = PositiveReciprocal(1.0f + r * g0 + g0 * g0);
      float h1 = PositiveReciprocal(1.0f + r * g1 + g1 * g1);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Preserve the rounded reciprocals before applying the two filters.
      __asm__("" : "+r"(h0), "+r"(h1));
#endif
      const Step s = svf_step(*aux * gain, g0, r + g0, h0,
                              &lp_hp_1, &lp_hp_2);
      mode_value += mode_increment;
      *out++ = mix(s, mode_value);
      const Step t = svf_step(*in_2++ * gain, g1, r + g1, h1,
                              &bp_1, &bp_2);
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
