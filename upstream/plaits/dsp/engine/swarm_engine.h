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
#include "plaits/dsp/oscillator/linear_run.h"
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
  
  // Returns true when a new grain begins.
  inline __attribute__((always_inline)) bool Step(
      float rate, bool burst_mode, bool start_burst) {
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
    return randomize;
  }

  // Whether the last evaluation gave the pitch that the grain keeps.
  inline bool spaced() const { return was_spaced_; }
  
  // The grain spacing selects both the pitch trajectory and the
  // amplitude curve. Only a change of mode resets the smoothing.
  inline __attribute__((always_inline)) float Evaluate(
      float size_ratio, float* expo_amount) {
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

// The sum of the saws which neither move in pitch nor wrap within a block:
// a first frame, then the first two differences of a parabola.
struct SwarmCurve {
  float first;
  float value;
  float slope;
  float bend;
};

class SwarmVoice {
 public:
  SwarmVoice() { }
  ~SwarmVoice() { }
  
  void Init(float rank) {
    rank_ = rank;
    envelope_.Init();
    settled_ = false;
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    frequency_ = 0.02f;
    saw_gain_ = 0.0f;
    x_ = 1.0f;
    y_ = 0.0f;
    epsilon_ = 0.0f;
    sine_gain_ = 0.0f;
    rotation_epsilon_ = -1.0f;
  }
  
  // The engine passes a null sine buffer when AUX is not read. The sine then
  // only keeps its phase. Pitch and spread moved unless same_controls is set.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  void Render(
      float f0,
      float density,
      bool start_burst,
      bool same_controls,
      float spread,
      float size_ratio,
      float* saw,
      float* sine,
      size_t size,
      SwarmCurve* curve) {
    // Burst mode is the only reachable mode (plaits_config.h).
    const bool new_grain = envelope_.Step(density, true, start_burst);
    float expo_amount;
    const bool was_spaced = envelope_.spaced();
    const float amplitude = envelope_.Evaluate(size_ratio, &expo_amount) *
        (1.0f / kNumSwarmVoices);

    // A spaced grain keeps its pitch. Once both oscillators have reached it
    // only their gains move.
    if (new_grain || !same_controls || !was_spaced || !envelope_.spaced()) {
      settled_ = false;
    }
    if (!settled_ || size != kBlockSize) {
      Move(f0, expo_amount, spread, amplitude, saw, sine, size);
      return;
    }

    const float step = 1.0f / static_cast<float>(kBlockSize);
    const bool silent = amplitude < kSilence && saw_gain_ < kSilence;
    const float f = frequency_;
    // The margin covers rounding of the phase additions and of this bound.
    if (phase_ + static_cast<float>(kBlockSize) * f < 1.9998f) {
      const float phase = phase_;
      const float next = next_sample_;
      phase_ = next_sample_ = AdvanceBlock(phase, f);
      if (!silent) {
        // The product of two straight lines, by its first two differences.
        const float gain_step = (amplitude - saw_gain_) * step;
        const float g = saw_gain_ + gain_step;
        const float bend = 2.0f * f * gain_step;
        const float x = (phase - 1.0f) + f;
        curve->first += (next - 1.0f) * g;
        curve->value += x * (g + gain_step);
        curve->slope += f * g + x * gain_step + bend;
        curve->bend += bend;
      }
      saw_gain_ = amplitude;
    } else {
      RenderSaw(0.0f, amplitude, saw, size);
    }

    const float level = amplitude * sine_scale_;
    if (silent || !sine) {
      sine_gain_ = level;
      Turn();
      return;
    }
    const float gain_step = (level - sine_gain_) * step;
    float g = sine_gain_;
    sine_gain_ = level;
    const float e = epsilon_;
    float x = x_;
    float y = y_;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t i = 0; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      x += e * y;
      g += gain_step;
      y -= e * x;
      sine[i] += g * x;
    }
    x_ = x;
    y_ = y;
  };
  
 private:
  // Eight grains below this level stay under a tenth of a 16-bit step.
  static constexpr float kSilence = 1.0e-7f;

  // The phase after a block of rounded additions (see AdvancePhase).
  static inline __attribute__((always_inline)) float AdvanceBlock(
      float phase, float f) {
    const float first = RoundedSum(phase, f);
    const float end = first + (RoundedSum(first, f) - first) *
        static_cast<float>(kBlockSize - 1);
    return __builtin_expect((FloatBits(phase) ^ FloatBits(end)) >> 23, 0)
        ? AdvancePhase(phase, f, kBlockSize) : end;
  }

  // Render a block in which the pitch may still move.
  __attribute__((noinline)) void Move(
      float f0, float expo_amount, float spread, float amplitude,
      float* saw, float* sine, size_t size) {
    // The maximum rank is 4/3, so detuning stays within 64 semitones.
    // Truncate the biased 8.8 pitch once for both table indices.
    const float pitch = 128.0f + 48.0f * expo_amount * spread * rank_;
    const int32_t cell = static_cast<int32_t>(pitch * 256.0f);
    f0 *= stmlib::lut_pitch_ratio_high[cell >> 8] *
        stmlib::lut_pitch_ratio_low[cell & 255];
    const float linear_amount = rank_ * (rank_ + 0.01f) * spread * 0.25f;
    f0 *= 1.0f + linear_amount;

    // Keep pitch, phase and the pending BLEP in a two-unit cycle.
    // This moves the output scale into the ramp and edge correction.
    const float frames = static_cast<float>(size);
    const float step =
        (FiniteMin(f0 * 2.0f, 2.0f * kMaxFrequency) - frequency_) / frames;
    // The gain fades to zero at a quarter of the sample rate.
    f0 = FiniteMin(f0, 0.25f);
    sine_scale_ = 1.0f - f0 * 4.0f;
    const float epsilon_step =
        (FastSineOscillator::Fast2Sin(f0) - epsilon_) / frames;
    const bool held = RoundedSum(frequency_, step) == frequency_ &&
        RoundedSum(epsilon_, epsilon_step) == epsilon_;
    RenderSaw(step, amplitude, saw, size);
    RenderSine(epsilon_step, amplitude * sine_scale_, sine, size);
    // At a fixed epsilon the circle is an ellipse and this form is constant.
    // Its norm then stays within bounds of which RenderSine checks wider ones.
    const float form = x_ * x_ + y_ * y_ + epsilon_ * x_ * y_;
    settled_ = held && form > 0.501f + 0.2505f * epsilon_ &&
        form < 1.998f - 0.999f * epsilon_;
  }

  __attribute__((noinline)) void RenderSaw(
      float step, float level, float* out, size_t size) {
    float f = frequency_;
    float g = saw_gain_;
    const float gain_step = (level - g) / static_cast<float>(size);
    float phase = phase_;
    float next_sample = next_sample_;
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
    for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      float this_sample = next_sample;
      next_sample = 0.0f;
      f += step;
      g += gain_step;
      phase += f;
      if (__builtin_expect(phase >= 2.0f, 0)) {
        phase -= 2.0f;
        const float t = phase / f;
        this_sample -= t * t;
        next_sample = (1.0f - t) * (1.0f - t);
      }
      next_sample += phase;
      out[i] += (this_sample - 1.0f) * g;
    }
    frequency_ = f;
    saw_gain_ = level;
    phase_ = phase;
    next_sample_ = next_sample;
  }

  // The magic circle of FastSineOscillator.
  __attribute__((always_inline)) void RenderSine(
      float step, float level, float* out, size_t size) {
    float x = x_;
    float y = y_;
    const float norm = x * x + y * y;
    if (__builtin_expect(norm <= 0.5f || norm >= 2.0f, 0)) {
      const float scale = stmlib::fast_rsqrt_carmack(norm);
      x *= scale;
      y *= scale;
    }
    float e = epsilon_;
    float g = sine_gain_;
    const float gain_step = (level - g) / static_cast<float>(size);
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
    for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      e += step;
      x += e * y;
      y -= e * x;
      g += gain_step;
      if (out) out[i] += g * x;
    }
    epsilon_ = e;
    sine_gain_ = level;
    x_ = x;
    y_ = y;
  }

  // Turn the settled sine by a whole block at once.
  __attribute__((always_inline)) void Turn() {
    if (__builtin_expect(rotation_epsilon_ != epsilon_, 0)) PrepareTurn();
    const float x = x_;
    const float y = y_;
    x_ = x * rotation_[0] + y * rotation_[1];
    y_ = x * rotation_[2] + y * rotation_[3];
  }

  __attribute__((noinline)) void PrepareTurn() {
    const float e = epsilon_;
    rotation_epsilon_ = e;
    for (int i = 0; i < 2; ++i) {
      float x = i ? 0.0f : 1.0f;
      float y = i ? 1.0f : 0.0f;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
      for (size_t j = 0; j < kBlockSize; ++j) {
        x += e * y;
        y -= e * x;
      }
      rotation_[i] = x;
      rotation_[2 + i] = y;
    }
  }

  float rank_;
  GrainEnvelope envelope_;
  bool settled_;

  float phase_;
  float next_sample_;
  float frequency_;
  float saw_gain_;

  float x_;
  float y_;
  float epsilon_;
  float sine_gain_;
  float sine_scale_;
  float rotation_[4];
  float rotation_epsilon_;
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
  float previous_f0_;
  float previous_spread_;
  
  DISALLOW_COPY_AND_ASSIGN(SwarmEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_SWARM_ENGINE_H_