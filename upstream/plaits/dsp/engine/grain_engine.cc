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
// Windowed sine segments.

#include <algorithm>

#include "plaits/dsp/engine/grain_engine.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void GrainEngine::Init(BufferAllocator* allocator) {
  grainlet_[0].Init();
  grainlet_[1].Init();
  // vosim_oscillator_.Init();
  z_oscillator_.Init();
  dc_blocker_[0].Init();
  dc_blocker_[1].Init();
}

PLAITS_COLD_INIT_ATTR void GrainEngine::Reset() {
  
}

void GrainEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float root = parameters.note;
  const float f0 = NoteToFrequency(root);
  
  const float f1 = NoteToFrequency(24.0f + 84.0f * parameters.timbre);
  const float ratio = SemitonesToRatio(-24.0f + 48.0f * parameters.harmonics);
  const float carrier_bleed = parameters.harmonics < 0.5f
      ? 1.0f - 2.0f * parameters.harmonics
      : 0.0f;
  const float carrier_bleed_fixed = carrier_bleed * (2.0f - carrier_bleed);
  const float carrier_shape = 0.33f + (parameters.morph - 0.33f) * \
      max(1.0f - f0 * 24.0f, 0.0f);
  
  // OUT is the grainlet pair and AUX the Z oscillator; they share nothing.
  // The side the caller does not read is not rendered; its carrier keeps its
  // phase relation to the other side's.
  // Release before hold: a jump from one end to the other does both, and
  // the side that comes back is the reference for the one that stops.
  if (parameters.resume & ENGINE_SKIP_AUX) {
    z_oscillator_.ReleasePhase(grainlet_[0].carrier_phase());
  } else if (parameters.resume & ENGINE_SKIP_OUT) {
    const float running = z_oscillator_.carrier_phase();
    grainlet_[0].ReleasePhase(running);
    grainlet_[1].ReleasePhase(running);
  }
  if (parameters.suspend & ENGINE_SKIP_AUX) {
    z_oscillator_.HoldPhase(grainlet_[0].carrier_phase());
  } else if (parameters.suspend & ENGINE_SKIP_OUT) {
    const float running = z_oscillator_.carrier_phase();
    grainlet_[0].HoldPhase(running);
    grainlet_[1].HoldPhase(running);
  }
  if (parameters.skip & ENGINE_SKIP_OUT) {
    RenderAuxAlone(parameters, aux, size);
    return;
  }
  grainlet_[0].RenderPair(grainlet_[1], f0, f1, f1 * ratio,
                         carrier_shape, carrier_bleed_fixed, out, aux, size);
  dc_blocker_[0].set_f(0.3f * f0);
  {
    const float g = dc_blocker_[0].g_;
    const float gi = dc_blocker_[0].gi_;
    float state = dc_blocker_[0].state_;
    for (size_t i = 0; i < size; ++i) {
      const float in = out[i] + aux[i];
      const float lp = (g * in + state) * gi;
      state = g * (in - lp) + lp;
      out[i] = in - lp;
    }
    dc_blocker_[0].state_ = state;
  }
  if (parameters.skip & ENGINE_SKIP_AUX) {
    return;
  }

  const float cutoff = NoteToFrequency(root + 96.0f * parameters.timbre);
  z_oscillator_.Render(
      f0,
      cutoff,
      parameters.morph,
      parameters.harmonics,
      aux,
      size);
  
  dc_blocker_[1].set_f(0.3f * f0);
  {
    const float g = dc_blocker_[1].g_;
    const float gi = dc_blocker_[1].gi_;
    float state = dc_blocker_[1].state_;
    for (size_t i = 0; i < size; ++i) {
      const float in = aux[i];
      const float lp = (g * in + state) * gi;
      state = g * (in - lp) + lp;
      aux[i] = in - lp;
    }
    dc_blocker_[1].state_ = state;
  }
}

// The AUX half of Render above, for when OUT is not read. It is a separate
// copy so that the both-outputs path stays exactly the code it was.
void GrainEngine::RenderAuxAlone(
    const EngineParameters& parameters, float* aux, size_t size) {
  const float root = parameters.note;
  const float f0 = NoteToFrequency(root);
  const float cutoff = NoteToFrequency(root + 96.0f * parameters.timbre);
  z_oscillator_.Render(
      f0,
      cutoff,
      parameters.morph,
      parameters.harmonics,
      aux,
      size);
  
  dc_blocker_[1].set_f(0.3f * f0);
  {
    const float g = dc_blocker_[1].g_;
    const float gi = dc_blocker_[1].gi_;
    float state = dc_blocker_[1].state_;
    for (size_t i = 0; i < size; ++i) {
      const float in = aux[i];
      const float lp = (g * in + state) * gi;
      state = g * (in - lp) + lp;
      aux[i] = in - lp;
    }
    dc_blocker_[1].state_ = state;
  }
}

}  // namespace plaits
