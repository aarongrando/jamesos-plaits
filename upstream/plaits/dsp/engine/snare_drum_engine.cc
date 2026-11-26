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
// 808 and synthetic snare drum generators.

#include "plaits/dsp/engine/snare_drum_engine.h"
#include "../../../../../hal/fm1_drum_profile.h"
#include "stmlib/utils/random.h"

#include <algorithm>

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void SnareDrumEngine::Init(BufferAllocator* allocator) {
  analog_snare_drum_.Init();
  synthetic_snare_drum_.Init();
}

PLAITS_COLD_INIT_ATTR void SnareDrumEngine::Reset() {
  
}

void SnareDrumEngine::Render(
    const EngineParameters& parameters,
    float* PLAITS_RENDER_OUT_RESTRICT out,
    float* PLAITS_RENDER_OUT_RESTRICT aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = EngineNoteToFrequency(parameters);
#if FM1_PLAITS_TRIGGER_ALWAYS_PATCHED
  /* Sustain (unpatched trigger) is unreachable in this firmware (see
   * plaits_config.h); a constant keeps both snares' RenderImpl<true, ...>
   * copies from being emitted. */
  const bool sustain = false;
#else
  const bool sustain = parameters.trigger & TRIGGER_UNPATCHED;
#endif
#if FM1_PLAITS_KIT_LOCAL_RNG
  uint32_t local_random_state = Random::state();
#endif
  
#if FM1_DRUM_PROFILE
  const fm1_drum_profile_scope_t main_scope =
      fm1_drum_profile_begin(FM1_DRUM_PROFILE_MAIN, static_cast<uint32_t>(size));
#endif
  // OUT is the analog snare and AUX the synthetic one. The snare the caller
  // does not read is not rendered. Each draws one random number per sample
  // from the shared sequence, so the skipped one's draws are still taken and
  // the other snare's noise keeps its exact values. A snare read again
  // starts from rest instead of resuming a held tail.
  if (parameters.resume & ENGINE_SKIP_OUT) analog_snare_drum_.Init();
  if (parameters.resume & ENGINE_SKIP_AUX) synthetic_snare_drum_.Init();
  if (parameters.skip & ENGINE_SKIP_OUT) {
#if FM1_PLAITS_KIT_LOCAL_RNG
    for (size_t i = 0; i < size; ++i) KitRandomWord(&local_random_state);
#else
    for (size_t i = 0; i < size; ++i) Random::GetWord();
#endif
  } else
  analog_snare_drum_.Render(
      sustain,
      parameters.trigger & TRIGGER_RISING_EDGE,
      parameters.accent,
      f0,
      parameters.timbre,
      parameters.morph,
      parameters.harmonics,
      out,
      size
#if FM1_PLAITS_KIT_LOCAL_RNG
      , &local_random_state
#endif
      );
#if FM1_DRUM_PROFILE
  fm1_drum_profile_end(main_scope);
  const fm1_drum_profile_scope_t aux_scope =
      fm1_drum_profile_begin(FM1_DRUM_PROFILE_AUX, static_cast<uint32_t>(size));
#endif
  
  if (parameters.skip & ENGINE_SKIP_AUX) {
#if FM1_PLAITS_KIT_LOCAL_RNG
    for (size_t i = 0; i < size; ++i) KitRandomWord(&local_random_state);
#else
    for (size_t i = 0; i < size; ++i) Random::GetWord();
#endif
  } else
  synthetic_snare_drum_.Render(
      sustain,
      parameters.trigger & TRIGGER_RISING_EDGE,
      parameters.accent,
      f0,
      parameters.timbre,
      parameters.morph,
      parameters.harmonics,
      aux,
      size
#if FM1_PLAITS_KIT_LOCAL_RNG
      , &local_random_state
#endif
      );
#if FM1_PLAITS_KIT_LOCAL_RNG
  Random::Seed(local_random_state);
#endif
#if FM1_DRUM_PROFILE
  fm1_drum_profile_end(aux_scope);
#endif
}

}  // namespace plaits
