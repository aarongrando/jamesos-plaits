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
// One voice of modal synthesis.

#include "plaits/dsp/engine/modal_engine.h"
#include "plaits_host.h"

#include <algorithm>

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void ModalEngine::Init(BufferAllocator* allocator) {
  temp_buffer_ = allocator->Allocate<float>(kMaxBlockSize);
  harmonics_lp_ = 0.0f;
  steady = true;
  Reset();
}

PLAITS_COLD_INIT_ATTR void ModalEngine::Reset() {
  voice_.Init();
}

PLAITS_MODAL_SMALL void ModalEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const bool trigger_unpatched = false;  // Unreachable here; see plaits_config.h.
#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  br_audio_model_substage_trace_t* profile =
      br_audio_model_substage_current_trace();
  if (profile) {
    (void)br_audio_model_substage_begin(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_PREP);
  }
#endif
  // The auxiliary output is the excitation itself. Render directly
  // into it unless the two outputs overlap.
  const uintptr_t a = reinterpret_cast<uintptr_t>(aux);
  const uintptr_t b = reinterpret_cast<uintptr_t>(out);
  const bool separate =
      size && (a < b ? b - a : a - b) >= size * sizeof(float);
#if PLAITS_RESONATOR_BLOCK_KERNELS
  // The resonator starts a separate output by itself.
  if (!separate)
#endif
  {
#pragma clang loop unroll(disable)
    for (size_t i = 0; i < size; ++i) out[i] = 0.0f;
  }
  if (!separate) fill(&aux[0], &aux[size], 0.0f);
  /* Match the 44.1 kHz time constant for each smoothing update. */
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
  const float harmonics_smoothing = 0.0137551406f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100 || PLAITS_ORIGINAL_CLOCK
  /* Reference rate: the official Mutable Instruments constant. */
  const float harmonics_smoothing = 0.01f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
  const float harmonics_smoothing = 0.00919124594f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
  const float harmonics_smoothing = 0.0114758271f;
#else
#error "Modal harmonics smoothing has no rate calibration for this source rate"
#endif
  
#if PLAITS_USE_RENDER_CHUNK24
  float rendered_harmonics;
#if FM1_MODAL20_RENDER_CHUNK24
  if (!parameters.in_blocks && size == kMaxBlockSize) {
    ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
    const float first = harmonics_lp_;
    ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
    rendered_harmonics = 0.5f * (first + harmonics_lp_);
  } else {
    ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
    rendered_harmonics = harmonics_lp_;
  }
#else
  if (!parameters.in_blocks && size == kMaxBlockSize) {
    /* Match the reference 12-frame smoothing time constant while holding
     * this call's control value across the 24-frame source render. */
    ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
  }
  ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
  rendered_harmonics = harmonics_lp_;
#endif
#else
  ONE_POLE(harmonics_lp_, parameters.harmonics, harmonics_smoothing);
  const float rendered_harmonics = harmonics_lp_;
#endif
  const float f0 = NoteToFrequency(parameters.note);
#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
  if (profile) {
    br_audio_model_substage_end(
        profile, BR_AUDIO_MODEL_SUBSTAGE_ID_PREP, 0u);
  }
#endif
  ModalVoice::StructureRamp ramp = {
    &harmonics_lp_, parameters.harmonics, harmonics_smoothing
  };
  // A normal voice renders excitation straight to AUX. For overlapping
  // outputs the available scratch holds just one short call at a time.
  // Larger requests still advance structure once per control interval.
  const bool grouped = parameters.in_blocks && separate &&
      size <= kMaxRunSize && !(size % kBlockSize);
  const size_t count = parameters.in_blocks && !grouped ? kBlockSize : size;
  for (size_t pos = 0; pos < size; pos += count) {
    voice_.Render(
        trigger_unpatched,
        !pos && (parameters.trigger & TRIGGER_RISING_EDGE),
        parameters.accent,
        f0,
        pos ? ramp.Next() : rendered_harmonics,
        parameters.timbre,
        parameters.morph,
#if BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
        profile,
#endif
        separate ? aux + pos : temp_buffer_,
        out + pos,
        separate ? nullptr : aux + pos,
        min(count, size - pos),
        grouped ? &ramp : nullptr);
  }
}

}  // namespace plaits
