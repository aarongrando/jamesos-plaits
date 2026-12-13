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
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
  // Split the phase word once. Keep the two table indices identical and
  // the unsigned fraction conversion independent of the indexed loads.
  uint32_t integral = phase >> (32 - kSineLUTBits);
  uint32_t fraction = phase << kSineLUTBits;
  __asm__("" : "+r"(integral), "+r"(fraction));
  float fraction_bits;
  __asm__("%0 = utof(%1)" : "=r"(fraction_bits) : "r"(fraction));
  return lut_sine[integral] + fm1_sine_slopes[integral] * fraction_bits;
#else
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep the phase word intact for the two table lookups on R3.
  __asm__("" : "+r"(phase));
#endif
  return SinePhaseWord<true>(phase);
#endif
}

// Interpolate frequencies in phase units. The power-of-two scale
// changes only the exponent for the bounded pitches and their ramps.
constexpr float kPhaseUnits = 4294967296.0f;

PLAITS_COLD_INIT_ATTR void FMEngine::Init(BufferAllocator* allocator) {
  carrier_phase_ = 0;
  modulator_phase_ = 0;
  sub_phase_ = 0;
  // A new model shares storage with the previous engine. Neither FIR
  // has a previous group of oversamples on the first render.
  carrier_fir_ = sub_fir_ = 0.0f;

  previous_carrier_frequency_ = a0 * kPhaseUnits;
  previous_modulator_frequency_ = a0 * kPhaseUnits;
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
      &previous_carrier_frequency_, NoteToFrequency(note) * kPhaseUnits, size);
  ParameterInterpolator modulator_frequency(
      &previous_modulator_frequency_,
      target_modulator_frequency * kPhaseUnits,
      size);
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

  const float kPmOffset = 2147483648.0f;  // 32 * 2^26
  const bool render_sub = !(parameters.skip & ENGINE_SKIP_AUX);
  static_assert(kOversampling == 4, "FM FIR has four ordered taps");
  // Select the output path once per block. Stepping held ramps produces
  // the same stored values and lets the per-frame controls die at the
  // loop boundary, keeping fewer values live across oversamples.
  auto render_block = [&](bool with_sub) __attribute__((always_inline)) {
    while (size--) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Finish the feedback update before starting the next four carriers.
      __asm__("" : "+r"(previous_sample));
#endif
      const float amount = amount_modulation.Next();
      const float feedback = feedback_modulation.Next();
      const uint32_t carrier_increment = static_cast<uint32_t>(
          carrier_frequency.Next());
      const float modulator_step = modulator_frequency.Next();
      const float amount_pm = amount * 67108864.0f;
      const float sub_pm = amount * 16777216.0f;
      const float phase_feedback = 0.5f * feedback * feedback;
      const float modulator_feedback_pm = (0.25f * feedback * feedback) *
          67108864.0f;

      // Save the four carriers before either FIR. Only the carrier feeds
      // back, so the sub oscillator can run later without changing phase
      // or the order of the two sums.
      // The sign of this sample's interpolated feedback selects exactly one
      // feedback route. All four oversamples use the same sign and amount.
      float samples[kOversampling];
      auto render_four = [&](bool frequency_feedback)
          __attribute__((always_inline)) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
        for (size_t j = 0; j < kOversampling; ++j) {
          const float increment = frequency_feedback
              ? modulator_step * (1.0f + previous_sample * phase_feedback)
              : modulator_step;
          modulator_phase += static_cast<uint32_t>(increment);
          carrier_phase += carrier_increment;
          const float modulator = FmSine(modulator_phase,
              frequency_feedback ? kPmOffset
                                 : modulator_feedback_pm * previous_sample +
                                       kPmOffset);
          const float carrier = FmSine(carrier_phase,
                                       amount_pm * modulator + kPmOffset);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
          __asm__("" : : "r"(carrier));
          // Keep the feedback sample in the R3 accumulator. The difference
          // is evaluated before the ordered multiply and add at each step.
          const float delta = carrier - previous_sample;
          __asm__("%0 += %1 * %2 (f)" : "+r"(previous_sample)
              : "r"(delta), "r"(0.05f));
#else
          ONE_POLE(previous_sample, carrier, 0.05f);
#endif
          samples[j] = carrier;
        }
      };
      if (__builtin_expect(feedback < 0.0f, 0)) {
        render_four(true);
      } else {
        render_four(false);
      }
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t j = 0; j < kOversampling; ++j) {
        accumulate(carrier_head, carrier_tail, j, samples[j]);
      }
      const uint32_t sub_increment = carrier_increment >> 1;
      if (with_sub) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Finish the carrier FIR before the sub lookups to limit spills.
        __asm__ volatile("" : "+r"(carrier_head), "+r"(carrier_tail),
                           "+r"(previous_sample));
#endif
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
        for (size_t j = 0; j < kOversampling; ++j) {
          sub_phase += sub_increment;
          const float sub = FmSine(sub_phase, sub_pm * samples[j] + kPmOffset);
          accumulate(sub_head, sub_tail, j, sub);
        }
        *aux++ = sub_head;
      } else {
        // AUX is silent but its phase still advances four times.
        sub_phase += static_cast<uint32_t>(kOversampling) * sub_increment;
      }
      *out++ = carrier_head;
      carrier_head = carrier_tail;
      sub_head = sub_tail;
      carrier_tail = sub_tail = 0.0f;
    }
  };
  if (render_sub) {
    render_block(true);
  } else {
    render_block(false);
  }
  carrier_phase_ = carrier_phase;
  modulator_phase_ = modulator_phase;
  sub_phase_ = sub_phase;
  previous_sample_ = previous_sample;
  carrier_fir_ = carrier_head;
  sub_fir_ = render_sub ? sub_head : 0.0f;
}

}  // namespace plaits
