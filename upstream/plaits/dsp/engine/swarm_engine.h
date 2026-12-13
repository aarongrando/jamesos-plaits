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
// Swarm of sawtooths and sines.

#ifndef PLAITS_DSP_ENGINE_SWARM_ENGINE_H_
#define PLAITS_DSP_ENGINE_SWARM_ENGINE_H_

#include "stmlib/dsp/polyblep.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/dsp/oscillator/string_synth_oscillator.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/resources.h"

namespace plaits {

const int kNumSwarmVoices = 8;

class GrainEnvelope {
 public:
  GrainEnvelope() { }
  ~GrainEnvelope() { }
  
  void Init() {
    from_ = 0.0f;
    interval_ = 1.0f;
    phase_ = 1.0f;
    fm_ = 0.0f;
    amplitude_ = 0.5f;
    was_spaced_ = false;
    filter_coefficient_ = 0.0f;
  }
  
  inline void Step(float rate, bool burst_mode, bool start_burst) {
    bool randomize = false;
    if (__builtin_expect(start_burst, 0)) {
      phase_ = 0.5f;
      fm_ = 16.0f;
      randomize = true;
    } else {
      phase_ += rate * fm_;
      if (__builtin_expect(phase_ >= 1.0f, 0)) {
        phase_ -= static_cast<float>(static_cast<int>(phase_));
        randomize = true;
      }
    }
    
    if (__builtin_expect(randomize, 0)) {
      from_ += interval_;
      interval_ = stmlib::Random::GetFloat() - from_;
      // Randomize the duration of the grain.
      if (burst_mode) {
        fm_ *= 0.8f + 0.2f * stmlib::Random::GetFloat();
      } else {
        fm_ = 0.5f + 1.5f * stmlib::Random::GetFloat();
      }
    }
  }
  
  // The grain spacing selects both the pitch trajectory and the
  // amplitude curve. Only a change of mode resets the smoothing.
  inline float Evaluate(float size_ratio, float* expo_amount) {
    const bool spaced = size_ratio >= 1.0f;
    float target_amplitude = 1.0f;
    if (__builtin_expect(spaced, 1)) {
      *expo_amount = from_;
      float phase = (phase_ - 0.5f) * size_ratio;
      // Both clipped endpoints land on sine cell 384, exactly -1.
      if (__builtin_fabsf(phase) >= 1.0f) {
        target_amplitude = 0.0f;
      } else {
        float e = ReadOffsetSine<true>(0.5f * phase + 1.25f);
        target_amplitude = 0.5f * (e + 1.0f);
      }
    } else {
      // Two overlapping grains become one continuous pitch ramp.
      *expo_amount = 2.0f * (from_ + interval_ * phase_) - 1.0f;
    }
    
    if (spaced != was_spaced_) {
      filter_coefficient_ = 0.5f;
    }
    filter_coefficient_ *= 0.95f;
    
    was_spaced_ = spaced;
    ONE_POLE(amplitude_, target_amplitude, 0.5f - filter_coefficient_);
    return amplitude_;
  }
  
 private:
  float from_;
  float interval_;
  float phase_;
  float fm_;
  float amplitude_;
  bool was_spaced_;
  float filter_coefficient_;
  
  DISALLOW_COPY_AND_ASSIGN(GrainEnvelope);
};

class AdditiveSawOscillator {
 public:
  AdditiveSawOscillator() { }
  ~AdditiveSawOscillator() { }

  inline void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    frequency_ = 0.02f;
    gain_ = 0.0f;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  inline void Render(
      float frequency,
      float level,
      float* out,
      size_t size) {
    // Keep pitch, phase and the pending BLEP in a two-unit cycle.
    // This moves the output scale into the ramp and edge correction.
    frequency *= 2.0f;
    // Short calls can remain edge-free above the 12-frame threshold.
    // Leave clamped frequencies on the regular path.
    if (frequency < 2.0f * kMaxFrequency &&
        TryNoWrap(frequency, level, out, size)) {
      return;
    }
    if (frequency >= 2.0f * kMaxFrequency) {
      frequency = 2.0f * kMaxFrequency;
    }
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator gain(&gain_, level, size);

    float next_sample = next_sample_;
    float phase = phase_;

    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;

      const float frequency = fm.Next();

      phase += frequency;

      if (__builtin_expect(phase >= 2.0f, 0)) {
        phase -= 2.0f;
        float t = phase / frequency;
        this_sample -= t * t;
        next_sample = (1.0f - t) * (1.0f - t);
      }

      next_sample += phase;
      *out++ += (this_sample - 1.0f) * gain.Next();
    }
    phase_ = phase;
    next_sample_ = next_sample;
  }

 private:
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#else
  __attribute__((noinline))
#endif
  bool TryNoWrap(
      float frequency, float level, float* out, size_t size) {
    const float high_frequency = FiniteMax(frequency_, frequency);
    // The 0.0002 margin covers rounding of all the ramp and phase
    // additions for up to 24 frames, as well as this bound.
    if (!size || size > kMaxBlockSize ||
        phase_ + static_cast<float>(size) * high_frequency >= 1.9998f) {
      return false;
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(size == 12, 1)) {
      // Avoid a taken branch per frame on the normal block. Advance
      // each ramp one rounded addition at a time even after unrolling.
      float f = frequency_;
      float vol = gain_;
      const float df = (frequency - f) / 12.0f;
      const float da = (level - vol) / 12.0f;
      float phase = phase_;
      float sample = next_sample_;
#pragma clang loop unroll_count(12)
      for (size_t i = 0; i < 12; ++i) {
#pragma clang fp reassociate(off)
        f += df;
        vol += da;
        out[i] += (sample - 1.0f) * vol;
        // Keep one running frequency to avoid spills in the unrolled loop.
        __asm__("" : "+r"(f));
        phase += f;
        sample = phase;
      }
      gain_ = vol;
      frequency_ = f;
      phase_ = next_sample_ = phase;
      return true;
    }
#endif
    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator gain(&gain_, level, size);
    float phase = phase_;
    float sample = next_sample_;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    while (size--) {
      *out++ += (sample - 1.0f) * gain.Next();
      phase += fm.Next();
      sample = phase;
    }
    phase_ = phase;
    next_sample_ = phase;
    return true;
  }

  // Oscillator state.
  float phase_;
  float next_sample_;

  // For interpolation of parameters.
  float frequency_;
  float gain_;

  DISALLOW_COPY_AND_ASSIGN(AdditiveSawOscillator);
};

class SwarmVoice {
 public:
  SwarmVoice() { }
  ~SwarmVoice() { }
  
  void Init(float rank) {
    rank_ = rank;
    envelope_.Init();
    saw_.Init();
    sine_.Init();
  }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  void Render(
      float f0,
      float density,
      bool burst_mode,
      bool start_burst,
      float spread,
      float size_ratio,
      float* saw,
      float* sine,
      size_t size) {
    // Burst mode is the only reachable mode (plaits_config.h).
    burst_mode = true;
    envelope_.Step(density, burst_mode, start_burst);
    
    const float scale = 1.0f / kNumSwarmVoices;
    float expo_amount;
    const float amplitude = envelope_.Evaluate(size_ratio, &expo_amount) * scale;

    // The maximum rank is 4/3, so detuning stays within 64 semitones.
    // Truncate the biased 8.8 pitch once for both table indices.
    const float pitch = 128.0f + 48.0f * expo_amount * spread * rank_;
    const int32_t cell = static_cast<int32_t>(pitch * 256.0f);
    f0 *= stmlib::lut_pitch_ratio_high[cell >> 8] *
        stmlib::lut_pitch_ratio_low[cell & 255];
    
    const float linear_amount = rank_ * (rank_ + 0.01f) * spread * 0.25f;
    f0 *= 1.0f + linear_amount;

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Let both oscillators share the normal-size dispatch. This also
    // lets the compiler use constant divisors on the wrapping saw path.
    if (__builtin_expect(size == kBlockSize, 1)) {
      saw_.Render(f0, amplitude, saw, kBlockSize);
      sine_.Render(f0, amplitude, sine, kBlockSize);
    } else
#endif
    {
      saw_.Render(f0, amplitude, saw, size);
      sine_.Render(f0, amplitude, sine, size);
    }
  };
  
 private:
  float rank_;

  GrainEnvelope envelope_;
  AdditiveSawOscillator saw_;
  FastSineOscillator sine_;
};

class SwarmEngine : public Engine {
 public:
  SwarmEngine() { }
  ~SwarmEngine() { }
  
  virtual void Init(stmlib::BufferAllocator* allocator);
  virtual void Reset();
  virtual void LoadUserData(const uint8_t* user_data) { }
  virtual void Render(const EngineParameters& parameters,
      float* out,
      float* aux,
      size_t size,
      bool* already_enveloped);
  
 private:
  SwarmVoice* swarm_voice_;
  
  DISALLOW_COPY_AND_ASSIGN(SwarmEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_SWARM_ENGINE_H_