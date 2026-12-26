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
  inline float amplitude() const { return amplitude_; }

  // Advance the phase, unless a new grain begins.
  inline __attribute__((always_inline)) bool Hold(float rate) {
    const float phase = phase_ + rate * fm_;
    if (__builtin_expect(phase >= 1.0f, 0)) return false;
    phase_ = phase;
    return true;
  }

  static inline __attribute__((always_inline)) float SpacedAmplitude(
      float phase, float size_ratio) {
    phase = (phase - 0.5f) * size_ratio;
    // Both clipped endpoints land on sine cell 384, exactly -1.
    if (__builtin_fabsf(phase) >= 1.0f) return 0.0f;
    const float e = ReadOffsetSine<true>(0.5f * phase + 1.25f);
    return 0.5f * (e + 1.0f);
  }

  // Evaluate() for a grain which was and remains spaced. Returns the change.
  inline __attribute__((always_inline)) float EvaluateSpaced(float size_ratio) {
    const float target = SpacedAmplitude(phase_, size_ratio);
    filter_coefficient_ *= 0.95f;
    const float change =
        (target - amplitude_) * (0.5f - filter_coefficient_);
    amplitude_ += change;
    return change;
  }
  
  // The grain spacing selects both the pitch trajectory and the
  // amplitude curve. Only a change of mode resets the smoothing.
  inline __attribute__((always_inline)) float Evaluate(
      float size_ratio, float* expo_amount) {
    const bool spaced = size_ratio >= 1.0f;
    float target_amplitude = 1.0f;
    if (__builtin_expect(spaced, 1)) {
      *expo_amount = from_;
      target_amplitude = SpacedAmplitude(phase_, size_ratio);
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

// The controls and buffers of one block, and the sum of the saws which do not
// wrap within it: a cubic in the frame, for a pitch and a gain which both move
// along straight lines.
struct SwarmBlock {
  float f0;
  float density;
  float spread;
  bool start_burst;
  float* saw;
  float* sine;  // Null when AUX is not read. The sine then only turns.
  size_t size;
  float curve[4];
};

class SwarmVoice {
 public:
  SwarmVoice() { }
  ~SwarmVoice() { }
  
  void Init(float rank) {
    rank_ = rank;
    envelope_.Init();
    fresh_ = true;
    settled_ = false;
    phase_ = 0.0f;
    pending_ = 0.0f;
    frequency_ = 0.02f;
    x_ = 1.0f;
    y_ = 0.0f;
    epsilon_ = 0.0f;
    sine_scale_ = 0.0f;
    rotation_epsilon_ = -1.0f;
  }

  // A spaced grain keeps its pitch. Once both oscillators have reached it only
  // their gains move, for blocks of kBlockSize frames with the same note and
  // spread. Returns false, with nothing changed, if anything else may move.
  inline __attribute__((always_inline)) bool RenderSettled(
      float size_ratio, SwarmBlock* block) {
    if (!settled_ || !(size_ratio >= 1.0f) ||
        !envelope_.Hold(block->density)) {
      return false;
    }
    const float from = envelope_.amplitude();
    const float change = envelope_.EvaluateSpaced(size_ratio);
    const float to = envelope_.amplitude();
    const bool silent = to < kSilence && from < kSilence;

    const float scale = 1.0f / static_cast<float>(kNumSwarmVoices);
    const float gain_step =
        change * (scale / static_cast<float>(kBlockSize));
    const float f = frequency_;
    const float phase = phase_;
    const float end = AdvanceBlock(phase, f);
    // The margin covers the rounding of a phase which changes binade.
    if (__builtin_expect(pending_ == 0.0f && end < 1.9998f, 1)) {
      phase_ = end;
      if (!silent) {
        const float g = from * scale + gain_step;
        const float x = phase - 1.0f;
        block->curve[0] += x * g;
        block->curve[1] += x * gain_step + f * g;
        block->curve[2] += f * gain_step;
      }
    } else {
      RenderSaw(0.0f, from * scale, to * scale, block->saw, kBlockSize);
    }

    float* sine = block->sine;
    if (silent || !sine) {
      Turn();
      return true;
    }
    const float sine_step = gain_step * sine_scale_;
    float g = from * scale * sine_scale_;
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
      g += sine_step;
      y -= e * x;
      sine[i] += g * x;
    }
    x_ = x;
    y_ = y;
    return true;
  }

  // Render any block.
  __attribute__((noinline)) void Render(float size_ratio, SwarmBlock* block) {
    const float scale = 1.0f / static_cast<float>(kNumSwarmVoices);
    const float from = fresh_ ? 0.0f : envelope_.amplitude() * scale;
    fresh_ = false;
    // Burst mode is the only reachable mode (plaits_config.h).
    envelope_.Step(block->density, true, block->start_burst);
    float expo_amount;
    const float to = envelope_.Evaluate(size_ratio, &expo_amount) * scale;
    Move(expo_amount, from, to, block);
  }
  
 private:
  // Eight grains below this level stay under a tenth of a 16-bit step.
  static constexpr float kSilence = 8.0e-7f;

  // The phase after a block of rounded additions (see AdvancePhase).
  static inline __attribute__((always_inline)) float AdvanceBlock(
      float phase, float f) {
    const float first = RoundedSum(phase, f);
    float second = RoundedSum(first, f);
    const float end = first + (second - first) *
        static_cast<float>(kBlockSize - 1);
    if (__builtin_expect((FloatBits(phase) ^ FloatBits(end)) >> 23, 0)) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 2; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        second += f;
      }
      return second;
    }
    return end;
  }

  // Keep the pitch calculation separate from the grain envelope on the
  // host. Folding its products together can select a different table cell.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#else
  __attribute__((noinline))
#endif
  float Detune(float f0, float expo_amount, float spread) const {
    // The maximum rank is 4/3, so detuning stays within 64 semitones.
    // Truncate the biased 8.8 pitch once for both table indices.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Retain the pitch-table boundaries of the R3 oscillator. Multiplying
    // by the envelope earlier can round a pitch into the next cell.
    int32_t cell;
    {
#pragma clang fp reassociate(off)
      cell = static_cast<int32_t>(32768.0f +
          ((rank_ * spread) * (48.0f * 256.0f)) * expo_amount);
    }
#else
    const float pitch = 128.0f + 48.0f * expo_amount * spread * rank_;
    const int32_t cell = static_cast<int32_t>(pitch * 256.0f);
#endif
    f0 *= stmlib::lut_pitch_ratio_high[cell >> 8] *
        stmlib::lut_pitch_ratio_low[cell & 255];
    const float linear_amount = rank_ * (rank_ + 0.01f) * spread * 0.25f;
    f0 *= 1.0f + linear_amount;

    return f0;
  }

  // Render a block in which the pitch may still move.
  inline __attribute__((always_inline)) void Move(
      float expo_amount, float from, float to, SwarmBlock* block) {
    const size_t size = block->size;
    float f0 = Detune(block->f0, expo_amount, block->spread);

    // Keep pitch, phase and the pending BLEP in a two-unit cycle.
    // This moves the output scale into the ramp and edge correction.
    const float frames = static_cast<float>(size);
    const float frequency = FiniteMin(f0 * 2.0f, 2.0f * kMaxFrequency);
    const float step = (frequency - frequency_) / frames;
    const float sine_from = from * sine_scale_;
    // The gain fades to zero at a quarter of the sample rate.
    f0 = FiniteMin(f0, 0.25f);
    sine_scale_ = 1.0f - f0 * 4.0f;
    const float epsilon = FastSineOscillator::Fast2Sin(f0);
    const float epsilon_step = (epsilon - epsilon_) / frames;
    const float n = static_cast<float>(kBlockSize);
    // Sum the frequency ramp before rounding to test for a possible wrap.
    // The same margin as for a fixed pitch covers the rounding of both ramps.
    if (size == kBlockSize && pending_ == 0.0f &&
        phase_ + n * frequency_ + (n * (n + 1) * 0.5f) * step < 1.9998f) {
      float f = frequency_;
      float phase = phase_;
      const float gain_step = (to - from) / frames;
      const float g = from + gain_step;
      const float x = phase - 1.0f;
      const float bend = 0.5f * step;
      const float slope = f + bend;
      block->curve[0] += x * g;
      block->curve[1] += x * gain_step + slope * g;
      block->curve[2] += slope * gain_step + bend * g;
      block->curve[3] += bend * gain_step;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 0; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        f += step;
        phase += f;
      }
      frequency_ = f;
      phase_ = phase;
    } else {
      RenderSaw(step, from, to, block->saw, size);
    }
    RenderSine(epsilon_step, sine_from, to * sine_scale_, block->sine, size);
    // Both ramps end within rounding of their targets. The voice settles
    // once the steps of a further block are too small to change either.
    const bool held = envelope_.spaced() &&
        RoundedSum(frequency_, (frequency - frequency_) / n) == frequency_ &&
        RoundedSum(epsilon_, (epsilon - epsilon_) / n) == epsilon_;
    // At a fixed epsilon the circle is an ellipse and this form is constant.
    // Its norm then stays within bounds of which RenderSine checks wider ones.
    const float form = x_ * x_ + y_ * y_ + epsilon_ * x_ * y_;
    settled_ = held && form > 0.501f + 0.2505f * epsilon_ &&
        form < 1.998f - 0.999f * epsilon_;
  }

  __attribute__((noinline)) void RenderSaw(
      float step, float g, float to, float* out, size_t size) {
    float f = frequency_;
    const float gain_step = (to - g) / static_cast<float>(size);
    float phase = phase_;
    float next_sample = phase + pending_;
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
    phase_ = phase;
    // The part of the last edge which falls on the next frame.
    pending_ = next_sample - phase;
  }

  // The magic circle of FastSineOscillator.
  __attribute__((always_inline)) void RenderSine(
      float step, float g, float to, float* out, size_t size) {
    float x = x_;
    float y = y_;
    const float norm = x * x + y * y;
    if (__builtin_expect(norm <= 0.5f || norm >= 2.0f, 0)) {
      const float scale = stmlib::fast_rsqrt_carmack(norm);
      x *= scale;
      y *= scale;
    }
    float e = epsilon_;
    const float gain_step = (to - g) / static_cast<float>(size);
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
    // Advance both columns of the rotation in the same loop.
    float xx = 1.0f, xy = 0.0f;
    float yx = 0.0f, yy = 1.0f;
#if defined(__clang__)
#pragma clang loop unroll_count(3)
#endif
    for (size_t j = 0; j < kBlockSize; ++j) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      xx += e * yx;
      xy += e * yy;
      yx -= e * xx;
      yy -= e * xy;
    }
    rotation_[0] = xx;
    rotation_[1] = xy;
    rotation_[2] = yx;
    rotation_[3] = yy;
  }

  float rank_;
  GrainEnvelope envelope_;
  bool fresh_;
  bool settled_;

  float phase_;
  float pending_;
  float frequency_;

  float x_;
  float y_;
  float epsilon_;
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
  float note_;
  float timbre_;
  float morph_;
  float harmonics_;
  size_t size_;
  float f0_;
  float density_;
  float size_ratio_;
  
  DISALLOW_COPY_AND_ASSIGN(SwarmEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_SWARM_ENGINE_H_