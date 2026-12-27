// Copyright 2021 Emilie Gillet.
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
// Multi-segment envelope generator.
//
// The classic constant-time design (as found in many other MI products) might
// cause differences in behavior from the original DX-series envelopes, in
// particular when jumping to the last segment before having reached the sustain
// phase.
//
// The unusual RenderAtSample() method allows the evaluation of the envelope at
// an arbitrary point in time, used in Plaits' "envelope scrubbing" feature.
//
// A couple of quirks from the DX-series' operator envelopes are implemented,
// namely:
// - vaguely logarithmic shape for ascending segments.
// - direct jump above a threshold for ascending segments.
// - specific logic and rates for plateaus.

#ifndef PLAITS_DSP_FM_ENVELOPE_H_
#define PLAITS_DSP_FM_ENVELOPE_H_

#include "plaits_config.h"
#include "stmlib/stmlib.h"

#include <algorithm>

#include "plaits/dsp/fm/dx_units.h"

namespace plaits {

namespace fm {

template<int num_stages=4, bool reshape_ascending_segments=false>
class Envelope {
 public:
  Envelope() { }
  ~Envelope() { }
  
  enum {
    NUM_STAGES = num_stages,
    PREVIOUS_LEVEL = -100
  };
  
  inline void Init() {
    Init(1.0f);
  }
  
  // The scale is applied by Set(); it is not stored (the state budget of the
  // engine is exact, the freed word holds the cached steady value).
  inline void Init(float scale) {
    (void)scale;
    stage_ = num_stages - 1;
    phase_ = 1.0f;
    start_ = 0.0f;
    for (int i = 0; i < num_stages; ++i) {
      increment_[i] = 0.001f;
      level_[i] = 1.0f / float(1 << i);
    }
    level_[num_stages - 1] = 0.0f;
    steady_gate_ = kMoving;
    linear_release_ = false;
  }

  // What outlives a patch change. Set() supplies everything else.
  struct State {
    float phase;
    float start;
    uint8_t stage;
  };

  PLAITS_COLD_INIT_ATTR inline void SaveState(State* dest) const {
    dest->phase = phase_;
    dest->start = start_;
    dest->stage = stage_;
  }

  // Call Set() before the next Render().
  PLAITS_COLD_INIT_ATTR inline void RestoreState(const State& src) {
    phase_ = src.phase;
    start_ = src.start;
    stage_ = src.stage;
    steady_gate_ = kMoving;
    linear_release_ = false;
  }

  // Directly copy the variables.
  void Set(const float increment[num_stages], const float level[num_stages]) {
    std::copy(&increment[0], &increment[num_stages], &increment_[0]);
    std::copy(&level[0], &level[num_stages], &level_[0]);
    steady_gate_ = kMoving;
    linear_release_ = false;
  }
  
  inline float RenderAtSample(float t, const float gate_duration) {
    if (t > gate_duration) {
      // Check how far we are into the release phase.
      const float phase = (t - gate_duration) * increment_[num_stages - 1];
      return phase >= 1.0f
          ? level_[num_stages - 1]
          : value(num_stages - 1, phase,
                RenderAtSample(gate_duration, gate_duration));
    }

    int stage = 0;
    for (; stage < num_stages - 1; ++stage) {
      const float stage_duration = 1.0f / increment_[stage];
      if (t < stage_duration) {
        break;
      }
      t -= stage_duration;
    }

    if (stage == num_stages - 1) {
      t -= gate_duration;
      if (t <= 0.0f) {
        return level_[num_stages - 2];
      } else if (t * increment_[num_stages - 1] > 1.0f) {
        return level_[num_stages - 1];
      }
    }
    return value(stage, t * increment_[stage], PREVIOUS_LEVEL);
  }
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Voice reads an envelope in its linear release directly, along with its
  // other controls. The first word holds stage_, steady_gate_ and then
  // linear_release_.
  enum LinearRelease {
    LINEAR_RELEASE_FLAG = 0x10000,
    LINEAR_RELEASE_PHASE = 4,
    LINEAR_RELEASE_START = 8,
    LINEAR_RELEASE_SLOPE = 12
  };

  __attribute__((always_inline)) inline int32_t phase_bits() const {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winvalid-offsetof"
    static_assert(
        __builtin_offsetof(Envelope, steady_gate_) == 1 &&
        __builtin_offsetof(Envelope, linear_release_) == 2 &&
        __builtin_offsetof(Envelope, phase_) == LINEAR_RELEASE_PHASE &&
        __builtin_offsetof(Envelope, start_) == LINEAR_RELEASE_START &&
        __builtin_offsetof(Envelope, cached_value_) == LINEAR_RELEASE_SLOPE &&
        sizeof(bool) == 1, "layout used by Voice");
#pragma clang diagnostic pop
    int32_t bits;
    __builtin_memcpy(&bits, &phase_, sizeof bits);
    return bits;
  }

  inline float release_increment() const {
    return increment_[num_stages - 1];
  }

  // Render<true>() after excluding a steady gate or continuing linear release.
  __attribute__((always_inline)) inline float RenderMoving(
      bool gate, float rate, float ad_scale, float release_scale) {
    return Advance(gate, rate, ad_scale, release_scale);
  }
#endif

  inline float Render(bool gate) {
    return Render(gate, 1.0f, 1.0f, 1.0f);
  }
  
  template<bool forward = false>
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((always_inline))
#endif
  inline float Render(
      bool gate,
      float rate,
      float ad_scale,
      float release_scale) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(!gate && linear_release_, 1)) {
      const float p = phase_ + increment_[num_stages - 1] * rate * release_scale;
      if (__builtin_expect(p < 1.0f, 1)) {
        phase_ = p;
        return p * cached_value_ + start_;
      }
    }
#endif
    // Held at the end of a segment (sustain or fully released): the phase is
    // pinned at 1.0 and value() is constant, so skip the stage logic. The phase
    // update is evaluated exactly as below; anything else takes the full path
    // with untouched state.
    if (gate == steady_gate_) {
      // SixOpEngine advances DX envelopes with nonnegative increments
      // and bounded controls. Once pinned, phase cannot fall below 1.
      if (forward) return cached_value_;
      const float p = phase_ + increment_[stage_] * rate * \
          (stage_ == num_stages - 1 ? release_scale : ad_scale);
      if (p >= 1.0f) {
        return cached_value_;
      }
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep the registers of the moving stages out of the caller's loop.
    if (forward) return Advance(gate, rate, ad_scale, release_scale);
#endif
    return AdvanceInline(gate, rate, ad_scale, release_scale);
  }

 private:
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((noinline)) float Advance(
      bool gate, float rate, float ad_scale, float release_scale) {
    return AdvanceInline(gate, rate, ad_scale, release_scale);
  }
#endif

  __attribute__((always_inline)) inline float AdvanceInline(
      bool gate, float rate, float ad_scale, float release_scale) {
    if (gate) {
      if (stage_ == num_stages - 1) {
        start_ = value();
        stage_ = 0;
        phase_ = 0.0f;
      }
    } else {
      if (stage_ != num_stages - 1) {
        start_ = value();
        stage_ = num_stages - 1;
        phase_ = 0.0f;
      }
    }
    phase_ += increment_[stage_] * rate * \
        (stage_ == num_stages - 1 ? release_scale : ad_scale);
    if (phase_ >= 1.0f) {
      if (stage_ >= num_stages - 2) {
        phase_ = 1.0f;
      } else {
        phase_ = 0.0f;
        ++stage_;
      }
      start_ = PREVIOUS_LEVEL;
    }
    
    const float result = value();
    const bool steady = stage_ >= num_stages - 2 && phase_ == 1.0f && \
        start_ == PREVIOUS_LEVEL;
    steady_gate_ = steady ? gate : kMoving;
    // An explicit start excludes a steady segment. Pitch releases are
    // always linear. Operator releases are linear only when falling or
    // flat. Reuse the cache for their slope until the stage or patch changes.
    linear_release_ = stage_ == num_stages - 1 && start_ != PREVIOUS_LEVEL &&
        (!reshape_ascending_segments || start_ >= level_[num_stages - 1]);
    cached_value_ = linear_release_ ? level_[num_stages - 1] - start_ : result;
    return result;
  }
  
  inline float value() {
    return value(stage_, phase_, start_);
  }
  
  inline float value(int stage, float phase, float start_level) {
   float from = start_level == PREVIOUS_LEVEL
       ? level_[stage == 0 ? num_stages - 1 : stage - 1] : start_level;
   float to = level_[stage];
   
   if (reshape_ascending_segments && from < to) {
     from = std::max(6.7f, from);
     to = std::max(6.7f, to);
     phase *= (2.5f - phase) * 0.666667f;
   }
   
   return phase * (to - from) + from;
  }

  uint8_t stage_;
  
 protected:
  static constexpr uint8_t kMoving = 2;  // Neither gate state is cached.
  uint8_t steady_gate_;
  bool linear_release_;
  
 private:
  float phase_;
  float start_;
  
 protected:
  float cached_value_;
  float increment_[num_stages];
  float level_[num_stages];
  
  DISALLOW_COPY_AND_ASSIGN(Envelope);
};

class OperatorEnvelope : public Envelope<4, true> {
 public:
  PLAITS_COLD_INIT_ATTR void Set(const uint8_t rate[NUM_STAGES], const uint8_t level[NUM_STAGES],
           uint8_t global_level, float scale) {
    // Configure levels.
    for (int i = 0; i < NUM_STAGES; ++i) {
      int level_scaled = OperatorLevel(level[i]);
      level_scaled = (level_scaled & ~1) + global_level - 133; // 125 ?
      level_[i] = 0.125f * \
          (level_scaled < 1 ? 0.5f : static_cast<float>(level_scaled));
    }
  
    // Configure increments.
    for (int i = 0; i < NUM_STAGES; ++i) {
      float increment = OperatorEnvelopeIncrement(rate[i]);
      float from = level_[(i - 1 + NUM_STAGES) % NUM_STAGES];
      float to = level_[i];
      
      if (from == to) {
        // Quirk: for plateaux, the increment is scaled.
        increment *= 0.6f;
        if (i == 0 && !level[i]) {
          // Quirk: the attack plateau is faster.
          increment *= 20.0f;
        }
      } else if (from < to) {
        from = std::max(6.7f, from);
        to = std::max(6.7f, to);
        if (from == to) {
          // Quirk: because of the jump, the attack might disappear.
          increment = 1.0f;
        } else {
          // Quirk: because of the weird shape, the rate is adjusted.
          increment *= 7.2f / (to - from);
        }
      } else {
        increment *= 1.0f / (from - to);
      }
      increment_[i] = increment * scale;
    }
    steady_gate_ = kMoving;
    linear_release_ = false;
  }
};

class PitchEnvelope : public Envelope<4, false> {
 public:
  PLAITS_COLD_INIT_ATTR void Set(const uint8_t rate[NUM_STAGES], const uint8_t level[NUM_STAGES],
           float scale) {
    // Configure levels.
    for (int i = 0; i < NUM_STAGES; ++i) {
      level_[i] = PitchEnvelopeLevel(level[i]);
    }
  
    // Configure increments.
    for (int i = 0; i < NUM_STAGES; ++i) {
      float from = level_[(i - 1 + NUM_STAGES) % NUM_STAGES];
      float to = level_[i];
      float increment = PitchEnvelopeIncrement(rate[i]);
      if (from != to) {
        increment *= 1.0f / __builtin_fabsf(from - to);
      } else if (i != NUM_STAGES - 1) {
        increment = 0.2f;
      }
      increment_[i] = increment * scale;
    }
    steady_gate_ = kMoving;
    linear_release_ = false;
  }
};

}  // namespace fm

}  // namespace plaits

#endif  // PLAITS_DSP_FM_ENVELOPE_H_
