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
    step_ = 0.0f;
    size_ratio_ = 0.0f;
    phase_ = 1.0f;
    fm_ = 0.0f;
    amplitude_ = 0.5f;
    was_spaced_ = false;
    hold_ = 0.0f;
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
      phase_ += step_;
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
      step_ = rate * fm_;
    }
    return randomize;
  }

  // The grain rate and size of the next blocks.
  inline void set_shape(float rate, float size_ratio) {
    step_ = rate * fm_;
    size_ratio_ = size_ratio;
  }

  // Whether the last evaluation gave the pitch that the grain keeps.
  inline bool spaced() const { return was_spaced_; }
  // Settled voices are left alone until the next grain, others never are.
  inline void set_settled(bool settled) { hold_ = settled ? 1.0f : 0.0f; }
  inline bool settled() const { return hold_ != 0.0f; }
  inline float amplitude() const { return amplitude_; }

  // Advance the phase, unless a new grain begins or the voice may move.
  inline __attribute__((always_inline)) bool Hold() {
    const float phase = phase_ + step_;
    if (__builtin_expect(phase >= hold_, 0)) return false;
    phase_ = phase;
    return true;
  }

  // The ratio carries a factor of 2^27, half a turn of the sine's phase word.
  // Powers of two leave every rounding of the envelope where it was.
  static constexpr float kRatioUnit = 134217728.0f;

  static inline __attribute__((always_inline)) float SpacedAmplitude(
      float phase, float size_ratio) {
    phase = (phase - 0.5f) * size_ratio;
    // Both clipped endpoints land on sine cell 384, exactly -1.
    if (__builtin_fabsf(phase) >= kRatioUnit) return 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
    const uint32_t word = static_cast<int32_t>(phase + 2.5f * kRatioUnit);
    const float e = SinePhaseWord(word << 4);
#else
    const float e = ReadOffsetSine<true>(phase * (0.5f / kRatioUnit) + 1.25f);
#endif
    return 0.5f * (e + 1.0f);
  }

  // Evaluate() for a grain which was and remains spaced.
  inline __attribute__((always_inline)) void EvaluateSpaced() {
    const float target = SpacedAmplitude(phase_, size_ratio_);
    filter_coefficient_ *= 0.95f;
    const float change =
        (target - amplitude_) * (0.5f - filter_coefficient_);
    amplitude_ += change;
  }
  
  // The grain spacing selects both the pitch trajectory and the
  // amplitude curve. Only a change of mode resets the smoothing.
  inline __attribute__((always_inline)) float Evaluate(float* expo_amount) {
    const float size_ratio = size_ratio_;
    const bool spaced = size_ratio >= kRatioUnit;
    float target_amplitude = 1.0f;
    // Most blocks with spaced grains do not come here, see RenderSettled().
    if (__builtin_expect(spaced, 0)) {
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
  float fm_;
  float from_;
  float interval_;
  bool was_spaced_;
  // The R3 loop over settled voices addresses these by byte offset.
  float phase_;
  float step_;  // Of the phase, in a block.
  float hold_;  // The phase at which RenderSettled() must hand over.
  float filter_coefficient_;
  float amplitude_;
  float size_ratio_;
  
  DISALLOW_COPY_AND_ASSIGN(GrainEnvelope);
};

// Shared controls and the two accumulated outputs of the current block.
struct SwarmBlock {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The settled loop addresses these by byte offset. The constants let it
  // load each one alongside an arithmetic operation.
  float* saw;
  float* sine;
  float to;
  const char* first;
  float limit;
  float minus_half;
  float filter_step;
  float half;
  float frames;
  float sine_offset;
  float one;
  float scale;
#else
  float* saw;
  float* sine;
#endif
  const float* end;  // Of all blocks of the saw.
  float density;
  float f0;
  float spread;
  bool start_burst;
  size_t size;
};

class SwarmVoice {
 public:
  SwarmVoice() { }
  ~SwarmVoice() { }
  
  inline void set_shape(float rate, float size_ratio) {
    envelope_.set_shape(rate, size_ratio);
  }
  // The voice may move from now on.
  inline void Unsettle(float spread) {
    envelope_.set_settled(false);
    const float linear_amount = rank_ * (rank_ + 0.01f) * spread * 0.25f;
    linear_ = 1.0f + linear_amount;
  }

  void Init(float rank) {
    rank_ = rank;
    envelope_.Init();
    saw_gain_ = 0.0f;
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    frequency_ = 0.02f;
    x_ = 1.0f;
    y_ = 0.0f;
    epsilon_ = 0.0f;
    sine_scale_ = 0.0f;
    sine_gain_ = 0.0f;
    saw_limit_ = 0.0f;
    linear_ = 1.0f;
  }

  // A spaced grain keeps its pitch. Once both oscillators have reached it only
  // their gains move, for blocks of kBlockSize frames with the same note and
  // spread. Returns false, with nothing changed, if anything else may move.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // On R3 this renders consecutive settled voices, at best up to the end of
  // the last block. Returns false, with the voice that may move, if it stops
  // before that.
  static inline __attribute__((always_inline)) bool RenderSettled(
      SwarmVoice** current, SwarmBlock* block) {
    static_assert(__builtin_offsetof(SwarmVoice, x_) == 40 &&
        __builtin_offsetof(SwarmVoice, silence_) == 84,
        "R3 swarm voice layout");
    static_assert(__builtin_offsetof(SwarmBlock, to) == 8 &&
        __builtin_offsetof(SwarmBlock, end) == 48,
        "R3 swarm block layout");
    register SwarmBlock* data __asm__("r0") = block;
    // Biased so that short offsets reach every field.
    register char* voice __asm__("r1") =
        reinterpret_cast<char*>(*current) + kBias;
    register uint32_t progress __asm__("r2");
    // Each # pairs two independent operations. The start of the next envelope
    // fills the free slots of the saw. In order, for each voice:
    //   phase' = phase + step, which must stay below hold
    //   grain = |(phase' - 0.5) * ratio|, silent from 2^27
    //   filter' = filter * 0.95, and the gain takes 0.5 - filter' of a step
    // Then twelve frames of the sine, and twelve frames of the saw, or the
    // equivalent of RenderSaw() if the phase has reached the limit.
    __asm__ volatile(
      "r7 = [r1+-28]\n"
      "r2 = [r1+-32]\n"
      "r3 = [r1+-20]\n"
      "r2 = r2 + r7 (f) #\n"
      "r7 = [r0+20]\n"
      "r4 = [r0+24]\n"
      "r9 = r2 + r7 (f) #\n"
      "r7 = [r1+-12]\n"
      "r3 = r3 * r4 (f) #\n"
      "r6 = [r0+12]\n"
      "r11 = r9 * r7 (f) #\n"
      "r7 = [r0+28]\n"
      "r10 = r11 & 0x7FFFFFFF #\n"
      "r4 = [r1+-24]\n"
      "r8 = r7 - r3 (f) #\n"
      "r5 = [r0+16]\n"
      ".Lvoice%=:\n"
      "iff (r2 >= r4) goto .Lslow%=\n"
      "r12 = 0\n"
      "iff (r10 >= r5) goto .Lsilent%=\n"
#if FM1_PLAITS_SINE_PAIRS
      "r7 = %[pairs]\n"
      "r4 = [r0+36]\n"
      "r13 = r11 + r4 (f) #\n"
      "r4 = [r0+28]\n"
      "r13 = ftoi(r13) (trunc) #\n"
      "r5 = [r0+40]\n"
      "r14 = r13 >> 19\n"
      "r7 <= insert(r14, p:3, l:9)\n"
      "r10 = r13 << 13 #\n"
      "r6 = [r7+4]\n"
      "r10 = utof(r10) #\n"
      "r7 = [r7+0]\n"
#else
      "r10 = %[slopes]\n"
      "r4 = [r0+36]\n"
      "r13 = r11 + r4 (f) #\n"
      "r4 = [r0+28]\n"
      "r13 = ftoi(r13) (trunc) #\n"
      "r5 = [r0+40]\n"
      "r14 = uextra(r13, p:19, l:9)\n"
      "r15 = %[sine]\n"
      "r14 = r14 << 2\n"
      "r6 = r10 + r14\n"
      "r10 = r13 << 13\n"
      "r7 = r15 + r14 #\n"
      "r6 = [r6+0]\n"
      "r10 = utof(r10) #\n"
      "r7 = [r7+0]\n"
#endif
      "r6 = r6 * r10 (f)\n"
      "r10 = r7 + r6 (f)\n"
      "r5 = r10 + r5 (f)\n"
      "r12 = r5 * r4 (f)\n"
      ".Lsilent%=:\n"
      "r5 = [r1+-16]\n"
      "r9 = r12 - r5 (f) #\n"
      "r7 = [r1+4]\n"
      "r9 = r8 * r9 (f) #\n"
      "r4 = [r0+44]\n"
      "r5 = r5 + r9 (f) #\n"
      "[r1+-32] = r2\n"
      "r4 = r5 * r4 (f) #\n"
      "r2 = [r1+8]\n"
      "r9 = r4 * r7 (f) #\n"
      "r7 = [r0+32]\n"
      "r9 = r9 - r2 (f) #\n"
      "r6 = [r1+-4]\n"
      "r9 = r9 / r7 (f) #\n"
      "r7 = [r1+0]\n"
      "r3 = r2 + r9 (f) #\n"
      "[r1+-20] = r3\n"
      "r10 = r7 * r6 (f) #\n"
      "r2 = [r1+-8]\n"
      "r11 = r3 + r9 (f) #\n"
      "[r1+-16] = r5\n"
      "r10 = r2 + r10 (f) #\n"
      "r5 = [r1+36]\n"
      "r12 = r7 * r10 (f) #\n"
      "r2 = [r0+4]\n"
      "r12 = r6 - r12 (f)\n"
      "r5 = umax(r2, r5) #\n"
      "[r0+8] = r4\n"
      "r4 = r7 * r12 (f)\n"
      "r3 = r3 * r10 (f)\n"
      "r4 = r10 + r4 (f)\n"
      "r10 = r11 + r9 (f)\n"
      "r13 = r7 * r4 (f)\n"
      "r11 = r11 * r4 (f)\n"
      "r12 = r12 - r13 (f) #\n"
      "r6 = [r5+4]\n"
      "r13 = r7 * r12 (f)\n"
      "r6 = r11 + r6 (f)\n"
      "r11 = r4 + r13 (f) #\n"
      "r4 = [r5+0]\n"
      "r13 = r7 * r11 (f) #\n"
      "[r2+4] = r6\n"
      "r3 = r3 + r4 (f)\n"
      "r12 = r12 - r13 (f)\n"
      "r13 = r10 * r11 (f) #\n"
      "[r2+0] = r3\n"
      "r14 = r7 * r12 (f) #\n"
      "r3 = [r5+8]\n"
      "r11 = r11 + r14 (f)\n"
      "r3 = r13 + r3 (f)\n"
      "r4 = r7 * r11 (f)\n"
      "r10 = r10 + r9 (f)\n"
      "r12 = r12 - r4 (f)\n"
      "r13 = r10 * r11 (f)\n"
      "r14 = r7 * r12 (f) #\n"
      "[r2+8] = r3\n"
      "r3 = r10 + r9 (f)\n"
      "r10 = r11 + r14 (f) #\n"
      "r4 = [r5+12]\n"
      "r6 = r7 * r10 (f)\n"
      "r4 = r13 + r4 (f)\n"
      "r11 = r12 - r6 (f)\n"
      "r4 = r3 * r10 (f) #\n"
      "[r2+12] = r4\n"
      "r6 = r7 * r11 (f)\n"
      "r12 = r3 + r9 (f)\n"
      "r10 = r10 + r6 (f) #\n"
      "r3 = [r5+16]\n"
      "r13 = r7 * r10 (f)\n"
      "r3 = r4 + r3 (f)\n"
      "r4 = r11 - r13 (f)\n"
      "r3 = r12 * r10 (f) #\n"
      "[r2+16] = r3\n"
      "r11 = r7 * r4 (f) #\n"
      "r6 = [r5+20]\n"
      "r10 = r10 + r11 (f)\n"
      "r3 = r3 + r6 (f)\n"
      "r11 = r7 * r10 (f)\n"
      "r6 = r12 + r9 (f)\n"
      "r11 = r4 - r11 (f)\n"
      "r4 = r6 * r10 (f)\n"
      "r3 = r7 * r11 (f) #\n"
      "[r2+20] = r3\n"
      "r6 = r6 + r9 (f)\n"
      "r10 = r10 + r3 (f) #\n"
      "r3 = [r5+24]\n"
      "r12 = r7 * r10 (f)\n"
      "r3 = r4 + r3 (f)\n"
      "r11 = r11 - r12 (f)\n"
      "r3 = r6 + r9 (f) #\n"
      "[r2+24] = r3\n"
      "r12 = r7 * r11 (f)\n"
      "r13 = r6 * r10 (f)\n"
      "r10 = r10 + r12 (f) #\n"
      "r4 = [r5+28]\n"
      "r6 = r7 * r10 (f)\n"
      "r4 = r13 + r4 (f)\n"
      "r11 = r11 - r6 (f)\n"
      "r6 = r3 * r10 (f)\n"
      "r12 = r7 * r11 (f) #\n"
      "[r2+28] = r4\n"
      "r3 = r3 + r9 (f)\n"
      "r10 = r10 + r12 (f) #\n"
      "r4 = [r5+32]\n"
      "r12 = r7 * r10 (f)\n"
      "r4 = r6 + r4 (f)\n"
      "r11 = r11 - r12 (f)\n"
      "r6 = r3 + r9 (f)\n"
      "r4 = r7 * r11 (f) #\n"
      "[r2+32] = r4\n"
      "r12 = r3 * r10 (f)\n"
      "r3 = r6 + r9 (f)\n"
      "r9 = r10 + r4 (f) #\n"
      "r4 = [r5+36]\n"
      "r10 = r6 * r9 (f) #\n"
      "[r1+8] = r3\n"
      "r6 = r12 + r4 (f) #\n"
      "r4 = [r5+40]\n"
      "r12 = r7 * r9 (f) #\n"
      "[r2+36] = r6\n"
      "r6 = r10 + r4 (f) #\n"
      "r4 = [r0+8]\n"
      "r10 = r11 - r12 (f) #\n"
      "[r2+40] = r6\n"
      "r6 = r7 * r10 (f)\n"
      "r6 = r9 + r6 (f) #\n"
      "r5 = [r5+44]\n"
      "r9 = r3 * r6 (f) #\n"
      "[r1+-8] = r6\n"
      "r5 = r9 + r5 (f) #\n"
      "r3 = [r0+32]\n"
      "[r2+44] = r5\n"
      "r5 = r7 * r6 (f) #\n"
      "r2 = [r1+12]\n"
      "r5 = r10 - r5 (f) #\n"
      "r6 = [r1+28]\n"
      "r7 = r4 - r2 (f) #\n"
      "r4 = [r1+20]\n"
      "r8 = r7 / r3 (f) #\n"
      "[r1+-4] = r5\n"
      "iff (r4 >= r6) goto .Lwrap%=\n"
      "r9 = r2 + r8 (f) #\n"
      "r2 = [r1+16]\n"
      "r3 = r9 + r8 (f)\n"
      "r12 = r4 + r2 (f) #\n"
      "r4 = [r0+40]\n"
      "r13 = r12 + r2 (f)\n"
      "r12 = r12 - r4 (f) #\n"
      "r5 = [r1+24]\n"
      "r12 = r12 * r3 (f)\n"
      "r14 = r3 + r8 (f)\n"
      "r15 = r5 - r4 (f)\n"
      "r10 = r13 + r2 (f)\n"
      "r3 = r15 * r9 (f)\n"
      "r5 = r13 - r4 (f)\n"
      "r6 = r14 + r8 (f)\n"
      "r9 = r5 * r14 (f)\n"
      "r13 = r10 - r4 (f) #\n"
      "r5 = [r1+36]\n"
      "r13 = r13 * r6 (f) #\n"
      "r7 = [r0+0]\n"
      "r14 = r10 + r2 (f)\n"
      "r5 = umax(r7, r5)\n"
      "r15 = r14 - r4 (f)\n"
      "r10 = r6 + r8 (f) #\n"
      "r6 = [r5+0]\n"
      "r15 = r15 * r10 (f)\n"
      "r6 = r3 + r6 (f) #\n"
      "r3 = [r5+8]\n"
      "r14 = r14 + r2 (f) #\n"
      "[r7+0] = r6\n"
      "r6 = r9 + r3 (f) #\n"
      "r3 = [r5+4]\n"
      "r9 = r10 + r8 (f) #\n"
      "[r7+8] = r6\n"
      "r6 = r12 + r3 (f) #\n"
      "r3 = [r5+16]\n"
      "r12 = r14 - r4 (f) #\n"
      "[r7+4] = r6\n"
      "r6 = r15 + r3 (f) #\n"
      "r3 = [r5+20]\n"
      "r12 = r12 * r9 (f) #\n"
      "[r7+16] = r6\n"
      "r14 = r14 + r2 (f)\n"
      "r6 = r12 + r3 (f) #\n"
      "r3 = [r5+12]\n"
      "r9 = r9 + r8 (f) #\n"
      "[r7+20] = r6\n"
      "r6 = r13 + r3 (f) #\n"
      "r3 = [r5+24]\n"
      "r12 = r14 - r4 (f) #\n"
      "[r7+12] = r6\n"
      "r6 = r14 + r2 (f)\n"
      "r12 = r12 * r9 (f)\n"
      "r9 = r9 + r8 (f)\n"
      "r13 = r6 + r2 (f)\n"
      "r3 = r12 + r3 (f)\n"
      "r12 = r6 - r4 (f) #\n"
      "r6 = [r5+28]\n"
      "r12 = r12 * r9 (f)\n"
      "r9 = r9 + r8 (f)\n"
      "r6 = r12 + r6 (f)\n"
      "r3 = r13 - r4 (f) #\n"
      "[r7+24] = r3\n"
      "r12 = r13 + r2 (f) #\n"
      "[r7+28] = r6\n"
      "r13 = r3 * r9 (f) #\n"
      "r3 = [r5+32]\n"
      "r14 = r12 + r2 (f)\n"
      "r6 = r13 + r3 (f) #\n"
      "r3 = [r5+36]\n"
      "r13 = r14 + r2 (f) #\n"
      "[r7+32] = r6\n"
      "r12 = r12 - r4 (f)\n"
      "r6 = r13 + r2 (f) #\n"
      "r2 = [r5+44]\n"
      "r9 = r9 + r8 (f) #\n"
      "[r1+20] = r6\n"
      "r14 = r14 - r4 (f) #\n"
      "[r1+24] = r6\n"
      "r12 = r12 * r9 (f) #\n"
      "r5 = [r5+40]\n"
      "r6 = r12 + r3 (f) #\n"
      "r3 = [r1+32]\n"
      "r9 = r9 + r8 (f) #\n"
      "[r7+36] = r6\n"
      "r12 = r13 - r4 (f)\n"
      "r6 = r9 + r8 (f) #\n"
      "r4 = [r0+28]\n"
      "r12 = r12 * r6 (f) #\n"
      "[r1+12] = r6\n"
      "r1 = r3 #\n"
      "r3 = [r0+24]\n"
      "r6 = r12 + r2 (f) #\n"
      "r2 = [r1+-20]\n"
      "r9 = r14 * r9 (f) #\n"
      "[r7+44] = r6\n"
      "r3 = r2 * r3 (f) #\n"
      "r2 = [r1+-32]\n"
      "r8 = r4 - r3 (f) #\n"
      "r4 = [r1+-28]\n"
      "r6 = r9 + r5 (f) #\n"
      "r5 = [r0+20]\n"
      "r2 = r2 + r4 (f) #\n"
      "r4 = [r1+-24]\n"
      "r9 = r2 + r5 (f) #\n"
      "r5 = [r1+-12]\n"
      "[r7+40] = r6\n"
      "r11 = r9 * r5 (f) #\n"
      "r5 = [r0+16]\n"
      "r10 = r11 & 0x7FFFFFFF #\n"
      "r6 = [r0+12]\n"
      ".Ltail%=:\n"
      "if (r1 != r6) goto .Lvoice%=\n"
      "r7 = r7 + 48 #\n"
      "r6 = [r0+4]\n"
      "r6 = r6 + 48 #\n"
      "[r0+0] = r7\n"
      "[r0+4] = r6\n"
      "r6 = [r0+48]\n"
      "if (r7 != r6) goto .Lvoice%=\n"
      "r2 = 1\n"
      "goto .Ldone%=\n"
      ".Lwrap%=:\n"
      "r12 = r2 #\n"
      "r5 = [r1+16]\n"
      "r2 = r4 #\n"
      "r7 = [r0+0]\n"
      "r9 = r5 #\n"
      "r3 = [r1+24]\n"
      "r11 = 0x40000000 #\n"
      "r5 = [r0+40]\n"
      "r10 = r5\n"
      "r14 = r3 - r10 (f)\n"
      "r6 = [r1+36]\n"
      "r6 = umax(r7, r6)\n"
      ".Lnext%=:\n"
      "r12 = r12 + r8 (f) #\n"
      "r4 = [r6+0]\n"
      "r5 = r2 + r9 (f)\n"
      "iff (r5 >= r11) goto .Lturn0%=\n"
      "r15 = r14 * r12 (f)\n"
      "r14 = r5 - r10 (f)\n"
      ".Lturned0%=:\n"
      "r3 = r15 + r4 (f)\n"
      "r12 = r12 + r8 (f) #\n"
      "r4 = [r6+4]\n"
      "r2 = r5 + r9 (f) #\n"
      "[r7+0] = r3\n"
      "iff (r2 >= r11) goto .Lturn1%=\n"
      "r15 = r14 * r12 (f)\n"
      "r14 = r2 - r10 (f)\n"
      ".Lturned1%=:\n"
      "r3 = r15 + r4 (f)\n"
      "r12 = r12 + r8 (f) #\n"
      "r4 = [r6+8]\n"
      "r5 = r2 + r9 (f) #\n"
      "[r7+4] = r3\n"
      "iff (r5 >= r11) goto .Lturn2%=\n"
      "r15 = r14 * r12 (f)\n"
      "r14 = r5 - r10 (f)\n"
      ".Lturned2%=:\n"
      "r3 = r15 + r4 (f)\n"
      "r12 = r12 + r8 (f) #\n"
      "r4 = [r6+12]\n"
      "r2 = r5 + r9 (f) #\n"
      "[r7+8] = r3\n"
      "r15 = r14 * r12 (f) #\n"
      "[r1+24] = r2\n"
      "iff (r2 >= r11) goto .Lturn3%=\n"
      "r14 = r2 - r10 (f)\n"
      ".Lturned3%=:\n"
      "r3 = r15 + r4 (f)\n"
      "[r7+12] = r3\n"
      "r7 = r7 + 16\n"
      "r6 = r6 + 16\n"
      "r3 = [r0+0]\n"
      "r3 = r7 - r3\n"
      "if (r3 != 48) goto .Lnext%=\n"
      "r3 = r12 #\n"
      "[r1+20] = r2\n"
      "[r1+12] = r3\n"
      "r1 = [r1+32]\n"
      "r7 = [r1+-28]\n"
      "r2 = [r1+-32]\n"
      "r3 = [r1+-20]\n"
      "r2 = r2 + r7 (f) #\n"
      "r7 = [r0+20]\n"
      "r4 = [r0+24]\n"
      "r9 = r2 + r7 (f) #\n"
      "r7 = [r1+-12]\n"
      "r3 = r3 * r4 (f) #\n"
      "r6 = [r0+12]\n"
      "r11 = r9 * r7 (f) #\n"
      "r7 = [r0+28]\n"
      "r10 = r11 & 0x7FFFFFFF #\n"
      "r4 = [r1+-24]\n"
      "r8 = r7 - r3 (f) #\n"
      "r5 = [r0+16]\n"
      "r7 = [r0+0]\n"
      "goto .Ltail%=\n"
      ".Lturn0%=:\n"
      "r5 = r5 - r11 (f)\n"
      "r15 = r5 / r9 (f)\n"
      "r13 = r15 * r15 (f)\n"
      "r13 = r2 - r13 (f)\n"
      "r13 = r13 - r10 (f)\n"
      "r3 = r10 - r15 (f)\n"
      "r3 = r3 * r3 (f)\n"
      "r3 = r3 + r5 (f)\n"
      "r14 = r3 - r10 (f) #\n"
      "[r1+24] = r3\n"
      "r15 = r13 * r12 (f)\n"
      "goto .Lturned0%=\n"
      ".Lturn1%=:\n"
      "r2 = r2 - r11 (f)\n"
      "r15 = r2 / r9 (f)\n"
      "r13 = r15 * r15 (f)\n"
      "r13 = r5 - r13 (f)\n"
      "r13 = r13 - r10 (f)\n"
      "r3 = r10 - r15 (f)\n"
      "r3 = r3 * r3 (f)\n"
      "r3 = r3 + r2 (f)\n"
      "r14 = r3 - r10 (f) #\n"
      "[r1+24] = r3\n"
      "r15 = r13 * r12 (f)\n"
      "goto .Lturned1%=\n"
      ".Lturn2%=:\n"
      "r5 = r5 - r11 (f)\n"
      "r15 = r5 / r9 (f)\n"
      "r13 = r15 * r15 (f)\n"
      "r13 = r2 - r13 (f)\n"
      "r13 = r13 - r10 (f)\n"
      "r3 = r10 - r15 (f)\n"
      "r3 = r3 * r3 (f)\n"
      "r3 = r3 + r5 (f)\n"
      "r14 = r3 - r10 (f) #\n"
      "[r1+24] = r3\n"
      "r15 = r13 * r12 (f)\n"
      "goto .Lturned2%=\n"
      ".Lturn3%=:\n"
      "r2 = r2 - r11 (f)\n"
      "r15 = r2 / r9 (f)\n"
      "r13 = r15 * r15 (f)\n"
      "r13 = r5 - r13 (f)\n"
      "r13 = r13 - r10 (f)\n"
      "r3 = r10 - r15 (f)\n"
      "r3 = r3 * r3 (f)\n"
      "r3 = r3 + r2 (f)\n"
      "r14 = r3 - r10 (f) #\n"
      "[r1+24] = r3\n"
      "r15 = r13 * r12 (f)\n"
      "goto .Lturned3%=\n"
      ".Lslow%=:\n"
      "r2 = 0\n"
      ".Ldone%=:\n"
      : "+r"(voice), "=r"(progress)
#if FM1_PLAITS_SINE_PAIRS
      : "r"(data), [pairs] "i"(fm1_sine_pairs)
#else
      : "r"(data), [sine] "i"(lut_sine), [slopes] "i"(fm1_sine_slopes)
#endif
      : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
        "r13", "r14", "r15", "memory", "cc");
    *current = reinterpret_cast<SwarmVoice*>(voice - kBias);
    return progress;
  }

  static const int kBias = 48;

  inline bool settled() const { return envelope_.settled(); }
  inline void set_silence(const float* silence) {
    silence_ = reinterpret_cast<uintptr_t>(silence);
  }
  inline void set_next(SwarmVoice* voice) {
    next_ = reinterpret_cast<char*>(voice) + kBias;
  }

#else
  inline __attribute__((always_inline)) bool RenderSettled(
      SwarmBlock* block) {
    if (!envelope_.Hold()) return false;
    envelope_.EvaluateSpaced();
    const float scale = 1.0f / static_cast<float>(kNumSwarmVoices);
    const float to = envelope_.amplitude() * scale;
    // A pulse correction affects the first sample of the following block.
    // Run the straight section only when all twelve steps stay below wrap.
    if (__builtin_expect(phase_ < saw_limit_, 1)) {
      RenderRun<false>(0.0f, to, block->saw);
    } else {
      RenderSaw(0.0f, to, block->saw, kBlockSize);
    }
    // Even between audible grains every frame rounds its own rotation. A zero
    // gain leaves the mixes as they are, so silence needs no path of its own.
    RenderSine<false>(0.0f, to * sine_scale_, block->sine, kBlockSize);
    return true;
  }
#endif

  // Render any block.
  inline __attribute__((always_inline)) void Render(SwarmBlock* block) {
    const float scale = 1.0f / static_cast<float>(kNumSwarmVoices);
    // Burst mode is the only reachable mode (plaits_config.h).
    envelope_.Step(block->density, true, block->start_burst);
    float expo_amount;
    const float to = envelope_.Evaluate(&expo_amount) * scale;
    Move(expo_amount, to, block);
  }
  
 private:
  // Keep the pitch calculation separate from the grain envelope on the
  // host. Folding its products together can select a different table cell.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#else
  __attribute__((noinline))
#endif
  float Detune(float f0, float expo_amount, float spread) const {
    // The maximum rank is 4/3, so detuning stays within 64 semitones.
    // Multiply in envelope order before truncating the biased 8.8 pitch.
    // Changing that order can select the adjacent pitch-table entry.
    f0 *= stmlib::SemitonesToRatio(48.0f * expo_amount * spread * rank_);
    return f0 * linear_;
  }

  // Render a block in which the pitch may still move.
  inline __attribute__((always_inline)) void Move(
      float expo_amount, float to, SwarmBlock* block) {
    const size_t size = block->size;
    float f0 = Detune(block->f0, expo_amount, block->spread);

    // Keep pitch, phase and the pending BLEP in a two-unit cycle.
    // This moves the output scale into the ramp and edge correction.
    const float frames = static_cast<float>(size);
    const float frequency = FiniteMin(f0 * 2.0f, 2.0f * kMaxFrequency);
    const float step = (frequency - frequency_) / frames;
    // The gain fades to zero at a quarter of the sample rate.
    f0 = FiniteMin(f0, 0.25f);
    sine_scale_ = 1.0f - f0 * 4.0f;
    const float epsilon = FastSineOscillator::Fast2Sin(f0);
    const float epsilon_step = (epsilon - epsilon_) / frames;
    const float n = static_cast<float>(kBlockSize);
    // Sum the frequency ramp before rounding to test for a possible wrap.
    // The same margin as for a fixed pitch covers the rounding of both ramps.
    if (__builtin_expect(size == kBlockSize &&
        phase_ + n * frequency_ + (n * (n + 1) * 0.5f) * step < 1.9998f, 1)) {
      RenderRun<true>(step, to, block->saw);
    } else {
      RenderSaw(step, to, block->saw, size);
    }
    RenderSine<true>(epsilon_step, to * sine_scale_, block->sine, size);
    // Both ramps end within rounding of their targets. The voice settles
    // once the steps of a further block are too small to change either.
    const bool held = size == kBlockSize && envelope_.spaced() &&
        RoundedSum(frequency_, (frequency - frequency_) / n) == frequency_ &&
        RoundedSum(epsilon_, (epsilon - epsilon_) / n) == epsilon_ &&
        KeepsNorm();
    if (held) saw_limit_ = 1.9998f - n * frequency_;
    envelope_.set_settled(held);
  }

  // Fix the registers of the product and the mix, so that R3 can issue each
  // load and store alongside the oscillator arithmetic.
  static inline __attribute__((always_inline)) void Mix(
      float* out, size_t i, float sample) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    register float add __asm__("r7") = sample;
    __asm__("" : "+r"(add));
    sample = add;
    register float sum __asm__("r4") = out[i];
    __asm__("" : "+r"(sum));
    sum += sample;
    __asm__("" : "+r"(sum));
    out[i] = sum;
#else
    out[i] += sample;
#endif
  }

  // Each saw rounds both ramps and adds into the mix in voice order.
  // Carry the rounded gain, not the target, into the next interpolation.
  template<bool moving>
  inline __attribute__((always_inline)) void RenderRun(
      float step, float to, float* out) {
    float f = frequency_;
    float g = saw_gain_;
    float phase = phase_;
    float sample = next_sample_;
    const float gain_step = (to - g) / static_cast<float>(kBlockSize);
#pragma clang loop unroll(full)
    for (size_t i = 0; i < kBlockSize; ++i) {
#pragma clang fp reassociate(off)
      if (moving) f += step;
      g += gain_step;
      Mix(out, i, (sample - 1.0f) * g);
      phase += f;
#if defined(__clang__)
      // Finish each frame before the next to keep the mix accesses paired.
      __asm__("" : "+r"(phase));
#endif
      sample = phase;
    }
    if (moving) frequency_ = f;
    saw_gain_ = g;
    phase_ = next_sample_ = phase;
  }

  __attribute__((noinline)) void RenderSaw(
      float step, float to, float* out, size_t size) {
    float f = frequency_;
    float g = saw_gain_;
    const float gain_step = (to - g) / static_cast<float>(size);
    float phase = phase_;
    float next_sample = next_sample_;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      float this_sample = next_sample;
      f += step;
      g += gain_step;
      phase += f;
      if (__builtin_expect(phase >= 2.0f, 0)) {
        phase -= 2.0f;
        const float t = phase / f;
        this_sample -= t * t;
        next_sample = (1.0f - t) * (1.0f - t);
        next_sample += phase;
      } else {
        next_sample = phase;
      }
      Mix(out, i, (this_sample - 1.0f) * g);
    }
    frequency_ = f;
    phase_ = phase;
    // The part of the last edge which falls on the next frame.
    next_sample_ = next_sample;
    saw_gain_ = g;
  }

  // One block of the rotation in RenderSine.
  static inline __attribute__((always_inline)) void Turn(
      float step, float gain_step, float* out,
      float* epsilon, float* cosine, float* sine, float* amplitude) {
    float e = *epsilon;
    float x = *cosine;
    float y = *sine;
    float g = *amplitude;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t i = 0; i < kBlockSize; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      e += step;
      x += e * y;
      y -= e * x;
      g += gain_step;
      Mix(out, i, g * x);
    }
    *epsilon = e;
    *cosine = x;
    *sine = y;
    *amplitude = g;
  }

  static inline __attribute__((always_inline)) void Normalize(
      float* x, float* y) {
    const float norm = *x * *x + *y * *y;
    if (__builtin_expect(norm <= 0.5f || norm >= 2.0f, 0)) {
      const float scale = stmlib::fast_rsqrt_carmack(norm);
      *x *= scale;
      *y *= scale;
    }
  }

  // Whether Normalize() has nothing to do for as long as the pitch holds.
  // Without rounding, q = x * x + y * y + e * x * y stays the same from frame
  // to frame, and the norm lies between q / (1 + e / 2) and q / (1 - e / 2).
  // The margins cover the rounding of kMaxHeldFrames.
  inline bool KeepsNorm() const {
    const float half = 0.5f * epsilon_;
    const float q = x_ * x_ + y_ * y_ + epsilon_ * x_ * y_;
    return q > 0.53f + 0.53f * half && q < 1.95f - 1.95f * half;
  }

  // The magic circle of FastSineOscillator.
  template<bool moving>
  __attribute__((always_inline)) void RenderSine(
      float step, float to, float* out, size_t size) {
    float g = sine_gain_;
    float x = x_;
    float y = y_;
    Normalize(&x, &y);
    float e = epsilon_;
    if (__builtin_expect(size == kBlockSize, 1)) {
      const float gain_step = (to - g) / static_cast<float>(kBlockSize);
      Turn(step, gain_step, out, &e, &x, &y, &g);
    } else {
      const float gain_step = (to - g) / static_cast<float>(size);
      for (size_t i = 0; i < size; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        e += step;
        x += e * y;
        y -= e * x;
        g += gain_step;
        Mix(out, i, g * x);
      }
    }
    if (moving) epsilon_ = e;
    sine_gain_ = g;
    x_ = x;
    y_ = y;
  }

  GrainEnvelope envelope_;

  float x_;
  float y_;
  float epsilon_;
  float sine_scale_;
  float sine_gain_;

  float saw_gain_;
  float frequency_;
  float phase_;
  float next_sample_;
  float saw_limit_;  // The phase from which a settled block may wrap.
  char* next_;  // The biased address of the voice after this one, on R3.
  // On R3, the address of a silent block that the first voice reads in place
  // of the outputs, which are not cleared then. Zero for the other voices.
  uintptr_t silence_;
  float linear_;  // The detuning of the voice which stays as grains change.

  float rank_;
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
  // The call that resets the counter can add up to kMaxRunSize frames.
  // KeepsNorm() covers this call plus at most kMaxHeldFrames - 1 more.
  static const uint32_t kMaxHeldFrames = 8192;

  SwarmVoice* swarm_voice_;
  SwarmBlock block_;
  uint32_t held_frames_;
  float* silence_;
  float note_;
  float timbre_;
  float morph_;
  float harmonics_;
  float density_;
  float size_ratio_;
  
  DISALLOW_COPY_AND_ASSIGN(SwarmEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_SWARM_ENGINE_H_