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
// 2 variable shape oscillators with sync, FM and crossfading.

#include "plaits/dsp/engine/virtual_analog_engine.h"

#include <algorithm>

#include "stmlib/dsp/parameter_interpolator.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void VirtualAnalogEngine::Init(BufferAllocator* allocator) {
  steady = true;
  primary_.Init();
  auxiliary_.Init();
  auxiliary_.set_master_phase(0.25f);
  sync_.Init();
  variable_saw_.Init();
  
  auxiliary_amount_ = 0.0f;
  xmod_amount_ = 0.0f;
  
  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize);
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogEngine::Reset() {
  
}

const float intervals[5] = {
  0.0f, 7.01f, 12.01f, 19.01f, 24.01f
};

inline float Squash(float x) {
  return x * x * (3.0f - 2.0f * x);
}

float VirtualAnalogEngine::ComputeDetuning(float detune) const {
  detune = 2.05f * detune - 1.025f;
  detune = FiniteClamp(detune, -1.0f, 1.0f);
  
  float sign = detune < 0.0f ? -1.0f : 1.0f;
  detune = detune * sign * 3.9999f;
  MAKE_INTEGRAL_FRACTIONAL(detune);
  
  float a = intervals[detune_integral];
  float b = intervals[detune_integral + 1];
  return (a + (b - a) * Squash(Squash(detune_fractional))) * sign;
}

// Write or add a buffer under a gain ramp. Returns the last gain.
static __attribute__((noinline)) float Mix(
    const float* in, RunMode mode, float gain, float step, float* out,
    size_t size) {
  for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    gain += step;
    const float x = in[i] * gain;
    out[i] = mode == RUN_ADD ? out[i] + x : x;
  }
  return gain;
}

// One synced oscillator into the mix. A held one renders in place.
static __attribute__((noinline)) float MixDualWave(
    VariableShapeOscillator* oscillator, float master_frequency,
    float frequency, float pw, float waveshape, RunMode mode, float gain,
    float step, float* temp, float* out, size_t size) {
  // Whether the oscillator can run held is independent of its destination.
  const bool fixed = RoundedSum(gain, step) == gain;
  if (VariableShapeOscillator::TryHeld<true>(
          oscillator, master_frequency, frequency, pw, waveshape,
          fixed ? mode : RUN_WRITE, fixed ? gain : 1.0f,
          fixed ? out : temp, size)) {
    if (fixed) return gain;
  } else {
    oscillator->RenderDualWave(
        master_frequency, frequency, pw, waveshape, temp, size);
  }
  return Mix(temp, mode, gain, step, out, size);
}

void VirtualAnalogEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {

#if VA_VARIANT == 0
  
  // 1 = variable waveshape controlled by TIMBRE.
  // 2 = variable waveshape controlled by MORPH, detuned by HARMONICS.
  // OUT = 1 + 2.
  // AUX = 1 + sync 2.
  const float auxiliary_detune = ComputeDetuning(parameters.harmonics);
  const float primary_f = NoteToFrequency(parameters.note);
  const float auxiliary_f = NoteToFrequency(parameters.note + auxiliary_detune);
  const float sync_f = NoteToFrequency(
      parameters.note + parameters.harmonics * 48.0f);

  float shape_1 = parameters.timbre * 1.5f;
  CONSTRAIN(shape_1, 0.0f, 1.0f);

  float pw_1 = 0.5f + (parameters.timbre - 0.66f) * 1.4f;
  CONSTRAIN(pw_1, 0.5f, 0.99f);

  float shape_2 = parameters.morph * 1.5f;
  CONSTRAIN(shape_2, 0.0f, 1.0f);

  float pw_2 = 0.5f + (parameters.morph - 0.66f) * 1.4f;
  CONSTRAIN(pw_2, 0.5f, 0.99f);
  
  primary_.Render(primary_f, pw_1, shape_1, temp_buffer_, size);
  auxiliary_.Render(auxiliary_f, pw_2, shape_2, aux, size);
  for (size_t i = 0; i < size; ++i) {
    out[i] = (aux[i] + temp_buffer_[i]) * 0.5f;
  }
  
  sync_.Render(primary_f, sync_f, pw_2, shape_2, aux, size);
  for (size_t i = 0; i < size; ++i) {
    aux[i] = (aux[i] + temp_buffer_[i]) * 0.5f;
  }

#elif VA_VARIANT == 1
  
  // 1 = variable waveshape controlled by MORPH.
  // 2 = variable waveshape controlled by MORPH.
  // OUT = crossfade between 1 + 2, 1, 1 sync 2 controlled by TIMBRE.
  // AUX = 2.
  
  float auxiliary_amount = max(0.5f - parameters.timbre, 0.0f) * 2.0f;
  auxiliary_amount *= auxiliary_amount * 0.5f;

  const float xmod_amount = max(parameters.timbre - 0.5f, 0.0f) * 2.0f;
  const float squashed_xmod_amount = xmod_amount * (2.0f - xmod_amount);

  const float auxiliary_detune = ComputeDetuning(parameters.harmonics);
  const float primary_f = NoteToFrequency(parameters.note);
  const float auxiliary_f = NoteToFrequency(parameters.note + auxiliary_detune);
  const float sync_f = primary_f * SemitonesToRatio(
      xmod_amount * (auxiliary_detune + 36.0f));

  float shape = parameters.morph * 1.5f;
  CONSTRAIN(shape, 0.0f, 1.0f);

  float pw = 0.5f + (parameters.morph - 0.66f) * 1.4f;
  CONSTRAIN(pw, 0.5f, 0.99f);

  primary_.Render(primary_f, pw, shape, out, size);
  sync_.Render(primary_f, sync_f, pw, shape, aux, size);

  ParameterInterpolator xmod_amount_modulation(
      &xmod_amount_,
      squashed_xmod_amount * (2.0f - squashed_xmod_amount),
      size);
  for (size_t i = 0; i < size; ++i) {
    out[i] += (aux[i] - out[i]) * xmod_amount_modulation.Next();
  }

  auxiliary_.Render(auxiliary_f, pw, shape, aux, size);

  ParameterInterpolator auxiliary_amount_modulation(
      &auxiliary_amount_,
      auxiliary_amount,
      size);
  for (size_t i = 0; i < size; ++i) {
    out[i] += (aux[i] - out[i]) * auxiliary_amount_modulation.Next();
  }
  
#elif VA_VARIANT == 2

  // 1 = variable square controlled by TIMBRE.
  // 2 = variable saw controlled by MORPH.
  // OUT = 1 + 2.
  // AUX = dual variable waveshape controlled by MORPH, self sync by TIMBRE.
  
  // Render monster sync to AUX. Nothing below reads it, so it is left out
  // when the caller does not read AUX; OUT's two oscillators are left out
  // when the caller does not read OUT. Each skipped oscillator keeps its
  // phase relation to the running one at the same frequency: primary_ with
  // sync_, auxiliary_ with variable_saw_.
  // Release before hold: a jump from one end to the other does both, and
  // the side that comes back is the reference for the one that stops.
  if (parameters.resume & ENGINE_SKIP_AUX) {
    primary_.ReleasePhase(sync_.master_phase());
    auxiliary_.ReleasePhase(variable_saw_.phase());
  } else if (parameters.resume & ENGINE_SKIP_OUT) {
    sync_.ReleasePhase(primary_.master_phase());
    variable_saw_.ReleasePhase(auxiliary_.master_phase());
  }
  if (parameters.suspend & ENGINE_SKIP_AUX) {
    primary_.HoldPhase(sync_.master_phase());
    auxiliary_.HoldPhase(variable_saw_.phase());
  } else if (parameters.suspend & ENGINE_SKIP_OUT) {
    sync_.HoldPhase(primary_.master_phase());
    variable_saw_.HoldPhase(auxiliary_.master_phase());
  }

  const float auxiliary_detune = ComputeDetuning(parameters.harmonics);
  const float auxiliary_note = parameters.note + auxiliary_detune;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // As in NoteToFrequency, clamp after subtracting the MIDI offset.
  const auto frequency = [](float pitch) {
    return a0 * 0.25f * SemitonesToRatio(FiniteClamp(pitch, -128.0f, 127.0f));
  };
  const float primary_f = frequency(parameters.note - 9.0f);
  const float auxiliary_f = frequency(auxiliary_note - 9.0f);
#else
  const float primary_f = NoteToFrequency(parameters.note);
  const float auxiliary_f = NoteToFrequency(auxiliary_note);
#endif

  if (!(parameters.skip & ENGINE_SKIP_AUX)) {
    const float sync_amount = parameters.timbre * parameters.timbre;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // R3 rounds the sync offset and the detuned note independently
    // before combining them. Preserve both when AUX is requested.
    const float offset = sync_amount * 48.0f - 9.0f;
    const float primary_sync_f = frequency(parameters.note + offset);
    const float auxiliary_sync_f = frequency(auxiliary_note + offset);
#else
    const float primary_sync_f = NoteToFrequency(
        parameters.note + sync_amount * 48.0f);
    const float auxiliary_sync_f = NoteToFrequency(
        auxiliary_note + sync_amount * 48.0f);
#endif

    float shape = parameters.morph * 1.5f;
    shape = FiniteClamp(shape, 0.0f, 1.0f);

    float pw = 0.5f + (parameters.morph - 0.66f) * 1.46f;
    pw = FiniteClamp(pw, 0.5f, 0.995f);

    MixDualWave(&primary_, primary_f, primary_sync_f, pw, shape,
                RUN_WRITE, -0.5f, 0.0f, temp_buffer_, aux, size);
    MixDualWave(&auxiliary_, auxiliary_f, auxiliary_sync_f, pw, shape,
                RUN_ADD, 0.5f, 0.0f, temp_buffer_, aux, size);
  }
  if (parameters.skip & ENGINE_SKIP_OUT) {
    return;
  }
  
  // Render double varishape to OUT.
  float square_pw = 1.3f * parameters.timbre - 0.15f;
  square_pw = FiniteClamp(square_pw, 0.005f, 0.5f);
  
  const float square_sync_ratio = parameters.timbre < 0.5f
      ? 0.0f
      : (parameters.timbre - 0.5f) * (parameters.timbre - 0.5f) * 4.0f * 48.0f;
  
  const float square_gain = FiniteMin(parameters.timbre * 8.0f, 1.0f);
  
  float saw_pw = parameters.morph < 0.5f
      ? parameters.morph + 0.5f
      : 1.0f - (parameters.morph - 0.5f) * 2.0f;
  saw_pw *= 1.1f;
  saw_pw = FiniteClamp(saw_pw, 0.005f, 1.0f);
    
  float saw_shape = 10.0f - 21.0f * parameters.morph;
  saw_shape = FiniteClamp(saw_shape, 0.0f, 1.0f);
  
  float saw_gain = 8.0f * (1.0f - parameters.morph);
  saw_gain = FiniteClamp(saw_gain, 0.02f, 1.0f);
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  const float square_sync_f = square_sync_ratio == 0.0f
      ? primary_f
      : frequency(parameters.note + (square_sync_ratio - 9.0f));
#else
  const float square_sync_f = square_sync_ratio == 0.0f
      ? primary_f
      : NoteToFrequency(parameters.note + square_sync_ratio);
#endif
  
  const float norm = 1.0f / FiniteMax(square_gain, saw_gain);
  const float per_frame = 1.0f / static_cast<float>(size);
  const float square_step =
      (square_gain * 0.3f * norm - auxiliary_amount_) * per_frame;
  const float saw_step = (saw_gain * 0.5f * norm - xmod_amount_) * per_frame;
  auxiliary_amount_ = MixDualWave(
      &sync_, primary_f, square_sync_f, square_pw, 1.0f, RUN_WRITE,
      auxiliary_amount_, square_step, temp_buffer_, out, size);
  const bool fixed = RoundedSum(xmod_amount_, saw_step) == xmod_amount_;
  if (variable_saw_.TryHeld(auxiliary_f, saw_pw, saw_shape,
                            fixed ? RUN_ADD : RUN_WRITE,
                            fixed ? xmod_amount_ : 1.0f,
                            fixed ? out : temp_buffer_, size)) {
    if (fixed) return;
  } else {
    variable_saw_.Render(auxiliary_f, saw_pw, saw_shape, temp_buffer_, size);
  }
  xmod_amount_ = Mix(temp_buffer_, RUN_ADD, xmod_amount_, saw_step, out, size);

#endif  // VA_VARIANT values

}

}  // namespace plaits
