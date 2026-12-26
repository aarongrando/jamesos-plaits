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
template<bool plain = false>
static inline __attribute__((always_inline)) float FmSine(
    uint32_t phase, float pm_arg) {
  phase += static_cast<uint32_t>(pm_arg) * 64u;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
  // Split the phase word once. Keep the two table indices identical and
  // the unsigned fraction conversion independent of the indexed loads.
  // Finish the PM sum before the two shifts. Without PM there is no
  // sum to repeat, so let both shifts read the accumulator directly.
  if (!plain) __asm__("" : "+r"(phase));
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
  steady = true;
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

struct FMControls {
  float amount_pm;
  float sub_pm;
  float modulator_step;
  float phase_feedback;
  float modulator_feedback_pm;
  uint32_t carrier_increment;
  uint32_t modulator_increment;
};

// Specialize both feedback routes for MAIN and MAIN+AUX. When feedback
// rounds away, share one loop and use a null AUX for MAIN alone.
template<FMEngine::Feedback route, bool with_sub>
__attribute__((noinline)) void FMEngine::RenderRun(
    const FMControls& c, float* out, float* aux, size_t size) {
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
  static_assert(kOversampling == 4, "FM FIR has four ordered taps");
  const uint32_t carrier_increment = c.carrier_increment;
  const uint32_t modulator_increment = c.modulator_increment;
  const float amount_pm = c.amount_pm;
  const float sub_pm = c.sub_pm;
  const float modulator_step = c.modulator_step;
  const float phase_feedback = c.phase_feedback;
  const float modulator_feedback_pm = c.modulator_feedback_pm;
  do {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Finish the feedback update before starting the next four carriers.
    __asm__("" : "+r"(previous_sample));
#endif
    // Save the four carriers before either FIR. Only the carrier feeds
    // back, so the sub oscillator can run later without changing phase
    // or the order of the two sums.
    float samples[kOversampling];
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t j = 0; j < kOversampling; ++j) {
        modulator_phase += route == FREQUENCY
            ? static_cast<uint32_t>(
                  modulator_step * (1.0f + previous_sample * phase_feedback))
            : modulator_increment;
        carrier_phase += carrier_increment;
        const float modulator = FmSine<route != PHASE>(
            modulator_phase, route == PHASE
                ? modulator_feedback_pm * previous_sample + kPmOffset
                : kPmOffset);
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
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t j = 0; j < kOversampling; ++j) {
      accumulate(carrier_head, carrier_tail, j, samples[j]);
    }
    const uint32_t sub_increment = carrier_increment >> 1;
    if (route == NONE ? aux != nullptr : with_sub) {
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
  } while (--size);
  carrier_phase_ = carrier_phase;
  modulator_phase_ = modulator_phase;
  sub_phase_ = sub_phase;
  previous_sample_ = previous_sample;
  carrier_fir_ = carrier_head;
  sub_fir_ = sub_head;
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
  
  const auto next_controls = [&](FMControls* c)
      __attribute__((always_inline)) {
    const float amount = amount_modulation.Next();
    const float feedback = feedback_modulation.Next();
    c->carrier_increment = static_cast<uint32_t>(carrier_frequency.Next());
    c->modulator_step = modulator_frequency.Next();
    c->modulator_increment = static_cast<uint32_t>(c->modulator_step);
    c->amount_pm = amount * 67108864.0f;
    c->sub_pm = amount * 16777216.0f;
    c->phase_feedback = 0.5f * feedback * feedback;
    c->modulator_feedback_pm = (0.25f * feedback * feedback) * 67108864.0f;
    return feedback < 0.0f;
  };
  // A ramp whose first rounded step returns its stored value keeps it for
  // the whole block. Otherwise render each frame with its own controls.
  const auto holds = [](float previous, float next)
      __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    __asm__("" : "+r"(next));
#endif
    return previous == next;
  };
  const bool held =
      holds(previous_carrier_frequency_, carrier_frequency.subsample(1.0f)) &&
      holds(previous_modulator_frequency_,
            modulator_frequency.subsample(1.0f)) &&
      holds(previous_amount_, amount_modulation.subsample(1.0f)) &&
      holds(previous_feedback_, feedback_modulation.subsample(1.0f));
  const bool render_sub = !(parameters.skip & ENGINE_SKIP_AUX);
  // For |feedback| < 2^-13, even allowing |previous_sample| up to 2,
  // the frequency multiplier changes by less than 2^-26 (half a step
  // below 1). The PM offset changes by less than 1 (half a step is 64).
  // Both round away. Keep the filter running for later feedback changes.
  if (held && size && __builtin_fabsf(previous_feedback_) < 1.0f / 8192.0f) {
    FMControls c;
    next_controls(&c);
    RenderRun<NONE>(c, out, render_sub ? aux : nullptr, size);
    return;
  }
  const size_t run = held ? size : 1;
  for (size_t i = 0; i < size; i += run) {
    FMControls c;
    if (next_controls(&c)) {
      if (render_sub) {
        RenderRun<FREQUENCY, true>(c, out + i, aux + i, run);
      } else {
        RenderRun<FREQUENCY, false>(c, out + i, aux + i, run);
      }
    } else if (render_sub) {
      RenderRun<PHASE, true>(c, out + i, aux + i, run);
    } else {
      RenderRun<PHASE, false>(c, out + i, aux + i, run);
    }
  }
}

}  // namespace plaits
