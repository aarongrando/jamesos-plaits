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
#include "plaits/dsp/fm/operator.h"

namespace plaits {

namespace fm {

#if FM1_FM_R3_KERNELS

// Voice handles the common linear segment in place. Pitch and operator
// envelopes share this state and the code that advances other segments.
template<int num_stages>
class EnvelopeCore {
 public:
  EnvelopeCore() { }
  ~EnvelopeCore() { }

  enum {
    NUM_STAGES = num_stages,
    PREVIOUS_LEVEL = -100
  };

  // What outlives a patch change. Set() supplies everything else.
  struct State {
    float phase;
    float start;
    uint8_t stage;
  };

  inline void Init(float scale) {
    (void)scale;
    const State state = { 1.0f, 0.0f, num_stages - 1 };
    RestoreState(state);
    for (int i = 0; i < num_stages; ++i) {
      increment_[i] = 0.001f;
      level_[i] = 1.0f / float(1 << i);
    }
    level_[num_stages - 1] = 0.0f;
  }

  PLAITS_COLD_INIT_ATTR inline void SaveState(State* dest) const {
    dest->phase = steady_gate_ == kMoving ? phase_ : 1.0f;
    dest->start = start_;
    dest->stage = stage_;
  }

  // Call Set() before the next update.
  PLAITS_COLD_INIT_ATTR inline void RestoreState(const State& src) {
    phase_ = src.phase;
    start_ = src.start;
    stage_ = src.stage;
    steady_gate_ = kMoving;
    segment_ = UNKNOWN;
  }

  // Where Voice finds a linear segment.
  enum Linear {
    LINEAR_PHASE = 4,
    LINEAR_FROM = 8,
    LINEAR_SLOPE = 12
  };

  __attribute__((always_inline)) inline int32_t phase_bits() const {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winvalid-offsetof"
    static_assert(
        __builtin_offsetof(EnvelopeCore, phase_) == LINEAR_PHASE &&
        __builtin_offsetof(EnvelopeCore, from_) == LINEAR_FROM &&
        __builtin_offsetof(EnvelopeCore, slope_) == LINEAR_SLOPE,
        "layout used by Voice");
#pragma clang diagnostic pop
    int32_t bits;
    __builtin_memcpy(&bits, &phase_, sizeof bits);
    return bits;
  }

  // What a block adds to the phase of a linear segment. The sum reaches 1
  // when there is more to do.
  inline float Step(bool gate, float rate, float scale) const {
#pragma clang fp reassociate(off)
    return segment_ != LINEAR || gate == (stage_ == num_stages - 1)
        ? 2.0f : increment_[stage_] * rate * scale;
  }

  // The update for a block, with this step.
  __attribute__((always_inline)) inline bool RenderLinear(
      float step, float* value) {
#pragma clang fp reassociate(off)
    const float p = phase_ + step;
    if (__builtin_expect(!(p < 1.0f), 0)) return false;
    phase_ = p;
    *value = p * slope_ + from_;
    return true;
  }

  // Held at the end of a segment (sustain or fully released).
  inline bool steady(bool gate) const { return gate == steady_gate_; }
  inline float resting_level() const { return from_; }

 protected:
  // Increments are nonnegative and controls bounded.
  __attribute__((noinline)) float Advance(
      bool gate, float rate, float scale, float* step, bool reshape) {
#pragma clang fp reassociate(off)
    if (gate == steady_gate_) {
      // Once pinned, the phase cannot fall below 1.
      phase_ = *step = 0.0f;
      return from_;
    }
    int stage = stage_;
    float phase = phase_;
    if (steady_gate_ != kMoving) {
      phase = 1.0f;
      steady_gate_ = kMoving;
      segment_ = UNKNOWN;
    }
    if (gate == (stage == num_stages - 1)) {
      SetSegment(stage, reshape);
      start_ = value(phase);
      stage = gate ? 0 : num_stages - 1;
      phase = 0.0f;
      segment_ = UNKNOWN;
    }
    float increment = increment_[stage] * rate * scale;
    phase += increment;
    bool pinned = false;
    if (phase >= 1.0f) {
      start_ = PREVIOUS_LEVEL;
      segment_ = UNKNOWN;
      pinned = stage >= num_stages - 2;
      if (pinned) {
        phase = 1.0f;
      } else {
        phase = 0.0f;
        ++stage;
        increment = increment_[stage] * rate * scale;
      }
    }
    stage_ = stage;
    if (segment_ == UNKNOWN) SetSegment(stage, reshape);
    const float result = value(phase);
    if (pinned) {
      // Go on as a flat segment. Its phase is no longer the real one.
      steady_gate_ = gate;
      segment_ = LINEAR;
      from_ = result;
      slope_ = phase = increment = 0.0f;
    }
    phase_ = phase;
    *step = segment_ == LINEAR ? increment : 2.0f;
    return result;
  }

 private:
  enum Segment { UNKNOWN, LINEAR, RISING };

  __attribute__((noinline)) void SetSegment(int stage, bool reshape) {
    float from = start_;
    if (from == PREVIOUS_LEVEL) {
      from = level_[stage == 0 ? num_stages - 1 : stage - 1];
    }
    float to = level_[stage];
    segment_ = LINEAR;
    if (reshape && from < to) {
      from = std::max(6.7f, from);
      to = std::max(6.7f, to);
      segment_ = RISING;
    }
    from_ = from;
    slope_ = to - from;
  }

  inline float value(float phase) const {
#pragma clang fp reassociate(off)
    if (segment_ == RISING) phase *= (2.5f - phase) * 0.666667f;
    return phase * slope_ + from_;
  }

  uint8_t stage_;

 protected:
  static constexpr uint8_t kMoving = 2;  // Neither gate state is at rest.
  // New levels and increments follow.
  inline void Restart() {
    if (steady_gate_ != kMoving) phase_ = 1.0f;
    steady_gate_ = kMoving;
    segment_ = UNKNOWN;
  }

 private:
  uint8_t steady_gate_;
  uint8_t segment_;
  float phase_;
  float from_;
  float slope_;
  float start_;

 protected:
  float increment_[num_stages];
  float level_[num_stages];

  DISALLOW_COPY_AND_ASSIGN(EnvelopeCore);
};

template<int num_stages=4, bool reshape_ascending_segments=false>
class Envelope : public EnvelopeCore<num_stages> {
 public:
  inline float Render(bool gate, float rate, float scale, float* step) {
    return this->Advance(gate, rate, scale, step, reshape_ascending_segments);
  }
};

#else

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
  }

  // Directly copy the variables.
  void Set(const float increment[num_stages], const float level[num_stages]) {
    std::copy(&increment[0], &increment[num_stages], &increment_[0]);
    std::copy(&level[0], &level[num_stages], &level_[0]);
    Restart();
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
  

  inline float Render(bool gate) {
    return Render(gate, 1.0f, 1.0f, 1.0f);
  }
  
  template<bool forward = false>
  inline float Render(
      bool gate,
      float rate,
      float ad_scale,
      float release_scale) {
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
    return AdvanceInline(gate, rate, ad_scale, release_scale);
  }

 private:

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
    cached_value_ = result;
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
  inline void Restart() { steady_gate_ = kMoving; }

  static constexpr uint8_t kMoving = 2;  // Neither gate state is cached.
  uint8_t steady_gate_;
  
 private:
  float phase_;
  float start_;
  
 protected:
  float cached_value_;
  float increment_[num_stages];
  float level_[num_stages];
  
  DISALLOW_COPY_AND_ASSIGN(Envelope);
};

#endif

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
    Restart();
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
    Restart();
  }
};

}  // namespace fm

}  // namespace plaits

#endif  // PLAITS_DSP_FM_ENVELOPE_H_
