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
// Classic 2-op FM found in Braids, Rings and Elements.

#include "plaits/dsp/engine/fm_engine.h"

#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/dsp/downsampler/4x_downsampler.h"

namespace plaits {

using namespace stmlib;


// SinePM with the phase-modulation argument already scaled: `pm_arg` is
// (pm + 32) * 2^26, i.e. what SinePM computes before converting to integer.
// Scaling by a power of two is exact, so callers fold it into their
// multiplicands (amount * 2^26 * modulator + 2^31 equals
// (amount * modulator + 32) * 2^26 bit for bit).
static inline __attribute__((always_inline)) float FmSine(
    uint32_t phase, float pm_arg) {
  phase += static_cast<uint32_t>(pm_arg) * 64u;
  const uint32_t integral = phase >> (32 - kSineLUTBits);
  const float fractional =
      static_cast<float>(phase << kSineLUTBits) / 4294967296.0f;
  const float a = lut_sine[integral];
  const float b = lut_sine[integral + 1];
  return a + (b - a) * fractional;
}

PLAITS_COLD_INIT_ATTR void FMEngine::Init(BufferAllocator* allocator) {
  carrier_phase_ = 0;
  modulator_phase_ = 0;
  sub_phase_ = 0;

  previous_carrier_frequency_ = a0;
  previous_modulator_frequency_ = a0;
  previous_amount_ = 0.0f;
  previous_feedback_ = 0.0f;
  previous_sample_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void FMEngine::Reset() {
  
}

void FMEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  
  // 4x oversampling
  const float note = parameters.note - 24.0f;
  
  const float ratio = Interpolate(
      lut_fm_frequency_quantizer,
      parameters.harmonics,
      128.0f);
  
  float modulator_note = note + ratio;
  float target_modulator_frequency = NoteToFrequency(modulator_note);
  CONSTRAIN(target_modulator_frequency, 0.0f, 0.5f);

  // Reduce the maximum FM index for high pitched notes, to prevent aliasing.
  float hf_taming = 1.0f - (modulator_note - 72.0f) * 0.025f;
  CONSTRAIN(hf_taming, 0.0f, 1.0f);
  hf_taming *= hf_taming;
  
  ParameterInterpolator carrier_frequency(
      &previous_carrier_frequency_, NoteToFrequency(note), size);
  ParameterInterpolator modulator_frequency(
      &previous_modulator_frequency_, target_modulator_frequency, size);
  ParameterInterpolator amount_modulation(
      &previous_amount_,
      2.0f * parameters.timbre * parameters.timbre * hf_taming,
      size);
  ParameterInterpolator feedback_modulation(
      &previous_feedback_, 2.0f * parameters.morph - 1.0f, size);
  
  // Oscillator state in locals: stores through out/aux may alias the float
  // member as far as the compiler knows, so keeping it in the object costs a
  // load and store per oversample.
  uint32_t carrier_phase = carrier_phase_;
  uint32_t modulator_phase = modulator_phase_;
  uint32_t sub_phase = sub_phase_;
  float previous_sample = previous_sample_;

  float carrier_head = carrier_fir_, carrier_tail = 0.0f;
  float sub_head = sub_fir_, sub_tail = 0.0f;
  auto accumulate = [](float& head, float& tail, size_t j, float sample)
      __attribute__((always_inline)) {
#if defined(__clang__) && __clang_major__ >= 12
#pragma clang fp reassociate(off)
#endif
    head += sample * lut_4x_downsampler_fir[3 - j];
    tail += sample * lut_4x_downsampler_fir[j];
  };

  // Per-sample controls and everything derived from them. When all four ramps
  // hold their stored bits for the block (the first interpolated step rounds
  // back to the stored value) they are computed once; otherwise every sample.
  const float max_uint32 = 4294967296.0f;
  uint32_t carrier_increment = 0;
  float modulator_step = 0.0f;
  float amount_pm = 0.0f;       // amount * 2^26
  float sub_pm = 0.0f;          // amount * 2^24
  float phase_feedback = 0.0f;
  float modulator_feedback_pm = 0.0f;  // modulator_feedback * 2^26
  bool frequency_feedback_route = false;
  auto set_controls = [&](float amount, float feedback, float carrier_f,
                          float modulator_f) __attribute__((always_inline)) {
    carrier_increment = static_cast<uint32_t>(max_uint32 * carrier_f);
    modulator_step = max_uint32 * modulator_f;
    amount_pm = amount * 67108864.0f;
    sub_pm = amount * 16777216.0f;
    phase_feedback = 0.5f * feedback * feedback;
    modulator_feedback_pm = (0.25f * feedback * feedback) * 67108864.0f;
    frequency_feedback_route = feedback < 0.0f;
  };
  const bool held = size != 0 &&
      amount_modulation.subsample(1.0f) == previous_amount_ &&
      feedback_modulation.subsample(1.0f) == previous_feedback_ &&
      carrier_frequency.subsample(1.0f) == previous_carrier_frequency_ &&
      modulator_frequency.subsample(1.0f) == previous_modulator_frequency_;
  if (held) {
    set_controls(previous_amount_, previous_feedback_,
                 previous_carrier_frequency_, previous_modulator_frequency_);
  }
  const float kPmOffset = 2147483648.0f;  // 32 * 2^26
  const bool render_sub = !(parameters.skip & ENGINE_SKIP_AUX);

  while (size--) {
    if (!held) {
      const float amount = amount_modulation.Next();
      const float feedback = feedback_modulation.Next();
      const float carrier_f = carrier_frequency.Next();
      const float modulator_f = modulator_frequency.Next();
      set_controls(amount, feedback, carrier_f, modulator_f);
    }

    // The sign of this sample's interpolated feedback selects exactly one
    // feedback route. All four oversamples use the same sign and amount.
    auto render_four = [&](bool frequency_feedback, bool render_sub)
        __attribute__((always_inline)) {
      auto step = [&](size_t j) __attribute__((always_inline)) {
        const float increment = frequency_feedback
            ? modulator_step * (1.0f + previous_sample * phase_feedback)
            : modulator_step;
        modulator_phase += static_cast<uint32_t>(increment);
        carrier_phase += carrier_increment;
        sub_phase += carrier_increment >> 1;
        const float modulator = FmSine(modulator_phase,
            frequency_feedback ? kPmOffset
                               : modulator_feedback_pm * previous_sample +
                                     kPmOffset);
        const float carrier = FmSine(carrier_phase,
                                     amount_pm * modulator + kPmOffset);
        ONE_POLE(previous_sample, carrier, 0.05f);
        accumulate(carrier_head, carrier_tail, j, carrier);
        if (render_sub) {
          const float sub = FmSine(sub_phase, sub_pm * carrier + kPmOffset);
          accumulate(sub_head, sub_tail, j, sub);
        }
      };
      static_assert(kOversampling == 4, "FM FIR has four ordered taps");
      step(0);
      step(1);
      step(2);
      step(3);
    };
    // AUX is the sub oscillator, which feeds nothing else. When the caller
    // does not read AUX only its phase is kept running.
    if (render_sub) {
      if (frequency_feedback_route) {
        render_four(true, true);
      } else {
        render_four(false, true);
      }
      *aux++ = sub_head;
    } else {
      if (frequency_feedback_route) {
        render_four(true, false);
      } else {
        render_four(false, false);
      }
    }

    *out++ = carrier_head;
    carrier_head = carrier_tail;
    sub_head = sub_tail;
    carrier_tail = sub_tail = 0.0f;
  }
  carrier_phase_ = carrier_phase;
  modulator_phase_ = modulator_phase;
  sub_phase_ = sub_phase;
  previous_sample_ = previous_sample;
  carrier_fir_ = carrier_head;
  sub_fir_ = render_sub ? sub_head : 0.0f;
}

}  // namespace plaits
