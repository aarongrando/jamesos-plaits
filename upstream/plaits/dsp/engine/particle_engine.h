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
// Filtered random pulses.

#ifndef PLAITS_DSP_ENGINE_PARTICLE_ENGINE_H_
#define PLAITS_DSP_ENGINE_PARTICLE_ENGINE_H_

#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/fx/diffuser.h"
#include "plaits/dsp/noise/particle.h"

namespace plaits {

const int kNumParticles = ParticleRing::kCount;

class ParticleEngine : public Engine {
 public:
  ParticleEngine() { }
  ~ParticleEngine() { }
  
  virtual void Init(stmlib::BufferAllocator* allocator);
  virtual void Reset();
  virtual void LoadUserData(const uint8_t* user_data) { }
  virtual void Render(const EngineParameters& parameters,
      float* out,
      float* aux,
      size_t size,
      bool* already_enveloped);

  // As Render, but reports whether every AUX sample is known to be +0.
  bool RenderParticles(const EngineParameters& parameters,
      float* out, float* aux, size_t size);

 private:
  // The impulses of one block, and how far it has been rendered.
  struct Strikes {
    size_t left;
    uint32_t any;  // Bit i: some particle is struck i frames from now.
    struct {
      uint32_t frames;  // The same for this particle.
      const float* next;
      float r, g, h;
      float pre_gain;
    } particle[kNumParticles];
    float impulse[kNumParticles * kMaxBlockSize];
  };

  void Draw(
      const EngineParameters& parameters,
      int first,
      bool sync,
      size_t size,
      float* aux,
      uint32_t* random_state,
      Strikes* strikes);
  float RenderStruckFrame(Strikes* strikes);

  ParticleRing ring_;
  Diffuser diffuser_;

  // The controls of the last call and what only depends on them.
  float note_;
  float timbre_;
  float morph_;
  float density_;
  ParticleRandomGate gate_;

  DISALLOW_COPY_AND_ASSIGN(ParticleEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_PARTICLE_ENGINE_H_