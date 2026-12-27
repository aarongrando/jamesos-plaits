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
// Simple modal synthesis voice with a mallet exciter:
// click -> LPF -> resonator.
// 
// The click is replaced by continuous white noise when the trigger input
// of the module is not patched.

#include "plaits/dsp/physical_modelling/modal_voice.h"

#include <algorithm>

#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/noise/dust.h"

namespace plaits {

using namespace std;
using namespace stmlib;

void ModalVoice::Init() {
  excitation_filter_.Init();
  resonator_.Init(0.015f, kMaxNumModes);
}

PLAITS_MODAL_SMALL void ModalVoice::Render(
    bool sustain,
    bool trigger,
    float accent,
    float f0,
    float structure,
    float brightness,
    float damping,
#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
    br_audio_model_substage_trace_t* profile,
#endif
    float* temp,
    float* out,
    float* aux,
    size_t size,
    const StructureRamp* ramp) {
  // Out of line, so the engine's constant does not reach here; drop the
  // unreachable sustain (unpatched trigger) exciter (plaits_config.h).
  sustain = false;
#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    (void)br_audio_model_substage_begin(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_PREP);
  }
#endif
  const float density = brightness * brightness;
  
  brightness += 0.25f * accent * (1.0f - brightness);
  damping += 0.25f * accent * (1.0f - damping);
  
  const float range = sustain ? 36.0f : 60.0f;
  const float f = sustain ? 4.0f * f0 : 2.0f * f0;
  const float cutoff = min(
      f * SemitonesToRatio((brightness * (2.0f - brightness) - 0.5f) * range),
      0.499f);
  const float q = sustain ? 0.7f : 1.5f;

#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    br_audio_model_substage_end(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_PREP, 0u);
  }
  if (profile) {
    (void)br_audio_model_substage_begin(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_EXCITER);
  }
#endif
  
  // Synthesize excitation signal.
  float impulse = 0.0f;
  if (trigger && !sustain) {
    const float attenuation = 1.0f - damping * 0.5f;
    const float amplitude = (0.12f + 0.08f * accent) * attenuation;
    impulse = amplitude * SemitonesToRatio(cutoff * cutoff * 24.0f) / cutoff;
  }
  // A click-free block into a filter at rest stays zero: skip the filter.
#if PLAITS_RESONATOR_BLOCK_KERNELS
  const bool filter = true;
#else
  const bool filter = sustain || trigger || !excitation_filter_.IsZero();
#endif
  if (filter) {
    excitation_filter_.Set(0, cutoff, q, 1.0f);
  }
#if PLAITS_RESONATOR_BLOCK_KERNELS
  // The resonator renders the click with whole control intervals.
  ResonatorSvf<1>* exciter = &excitation_filter_;
  if (aux || !size || size % kBlockSize || size > kMaxRunSize) {
#pragma clang loop unroll(disable)
    for (size_t i = 0; i < size; ++i) {
      temp[i] = 0.0f;
      // The caller has cleared overlapping outputs.
      if (!aux) out[i] = 0.0f;
    }
    if (trigger && size) temp[0] = impulse;
    exciter->Process<FILTER_MODE_LOW_PASS, false, 1>(0, temp, temp, size);
    exciter = nullptr;
  }
#else
  {
    if (sustain) {
      const float dust_f = 0.00005f + 0.99995f * density * density;
      for (size_t i = 0; i < size; ++i) {
        temp[i] = Dust(dust_f) * (4.0f - dust_f * 3.0f) * accent;
      }
    } else {
      for (size_t i = 0; i < size; ++i) temp[i] = 0.0f;
      if (trigger) temp[0] = impulse;
    }
    if (filter) {
      excitation_filter_.Process<FILTER_MODE_LOW_PASS, false, 1>(
          0, temp, temp, size);
    }
  }
#endif

#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    br_audio_model_substage_end(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_EXCITER,
        static_cast<uint32_t>(size));
    (void)br_audio_model_substage_begin(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_AUX_COPY);
  }
#endif
  // A null aux means temp already points to the auxiliary output.
  if (aux) {
#pragma clang loop unroll(disable)
    for (size_t i = 0; i < size; ++i) {
      aux[i] += temp[i];
    }
  }

#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    br_audio_model_substage_end(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_AUX_COPY,
        static_cast<uint32_t>(size));
    (void)br_audio_model_substage_begin(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_RESONATOR);
  }
#endif
  
#if PLAITS_RESONATOR_BLOCK_KERNELS
  resonator_.ProcessBlocks(
      f0, structure, brightness, damping, exciter, impulse, temp, out, size,
      ramp);
#else
  resonator_.Process(f0, structure, brightness, damping, temp, out, size, ramp);
#endif

#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    br_audio_model_substage_end(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_RESONATOR,
        static_cast<uint32_t>(size));
  }
#endif
}

}  // namespace plaits
