/* SPDX-License-Identifier: MIT
 *
 * The output stage of Voice::RenderDirect: raw engine frames through the
 * limiter and the low-pass gate to 16 bits. OUT and AUX share the cutoff and
 * keep their own filter, gain and 16-bit clipping, as with LowPassGate.
 *
 * The filter is the low-pass of stmlib::Svf (same cutoff law, resonance 0.4)
 * in a direct form whose zeros need no multiplication:
 *
 *   w = b0 x - a w' - b q',   q = w + w',   y = q + q'
 *
 * ( ' = previous sample). A cutoff change keeps the charge of the two
 * integrators of the Svf, s2 = 2 q' and s1 = 2 (2 w' - q') / g, so a moving
 * gate behaves like the original.
 */
#ifndef PLAITS_DSP_FX_OUTPUT_GATE_H_
#define PLAITS_DSP_FX_OUTPUT_GATE_H_

#include "plaits/dsp/dsp.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"

namespace plaits {

/* Raw frames of one output that the voice keeps: up to four engine chunks go
 * through the output stage together. AUX is stored right after OUT. */
const size_t kRawFrames = 2 * kMaxBlockSize;

inline __attribute__((always_inline)) int32_t VoiceSample(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  int32_t sample = 1 + static_cast<int32_t>(x);
  __asm__("%0 = sat16(%0) (s)" : "+r"(sample));
  return sample;
#else
  return stmlib::Clip16(1 + static_cast<int32_t>(x));
#endif
}

/* stmlib::Limiter without its output gain of `pre_gain` times 0.8, which the
 * caller folds into the next gain. A sample is only written when the limiter
 * reduces it. Returns the new peak, the limiter's own state. */
template<bool unity>
__attribute__((noinline)) float LimitInPlace(
    float peak, float pre_gain, float* in_out, size_t size) {
  auto next = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
    const float s = *in_out;
    const float error = __builtin_fabsf(unity ? s : s * pre_gain) - peak;
    peak += (error > 0.0f ? 0.05f : 0.00002f) * error;
    if (__builtin_expect(peak > 1.0f, 0)) *in_out = s / peak;
    ++in_out;
  };
  for (size_t i = size >> 2; i; --i) { next(); next(); next(); next(); }
  for (size &= 3; size; --size) next();
  return peak;
}

class OutputGate {
 public:
  void Init() {
    frequency_ = -1.0f;
    g_ = 1.0f;
    b0_ = a_ = b_ = 0.0f;
    for (int i = 0; i < 2; ++i) {
      channel_[i].w = channel_[i].q = 0.0f;
      channel_[i].gain = channel_[i].target = 0.0f;
      channel_[i].scale = channel_[i].level = 0.0f;
    }
  }

  void Rest(int channel) { channel_[channel].w = channel_[channel].q = 0.0f; }

  void set_frequency(float frequency) {
    if (frequency == frequency_) return;
    frequency_ = frequency;
    const float g = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(frequency);
    const float g2 = g * g;
    const float rg = (1.0f / 0.4f) * g;
    const float h = 1.0f / (1.0f + rg + g2);
    const float ratio = g / g_;
    b0_ = g2 * h;
    b_ = (1.0f - rg + g2) * h;
    a_ = 2.0f * (g2 - 1.0f) * h - b_;
    g_ = g;
    for (int i = 0; i < 2; ++i) {
      const float half = 0.5f * channel_[i].q;
      channel_[i].w = (channel_[i].w - half) * ratio + half;
    }
  }

  /* The gain at the end of the coming chunk; it moves there linearly from
   * the last one, which may be another engine's. `scale` is what this
   * engine's raw frames still lack and holds for the whole chunk. A step
   * below 1/32 of a 16-bit step at full scale is taken at once. Returns
   * whether the gain moves. */
  bool set_gain(int channel, float target, float scale) {
    Channel& c = channel_[channel];
    c.target = target;
    c.scale = scale * b0_;
    c.level = target * c.scale;
    if (__builtin_fabsf(target - c.gain) > 0.03f) return true;
    c.gain = target;
    return false;
  }
  void Settle(int channel) { channel_[channel].gain = channel_[channel].target; }

  /* One output, gain at rest. */
  __attribute__((noinline)) void One(int channel, const float* in,
                                     int16_t* out, size_t size) {
    Channel& c = channel_[channel];
    const float a = a_;
    const float b = b_;
    const float gain = c.level;
    float w = c.w;
    float q = c.q;
    auto next = [&]() __attribute__((always_inline)) {
      *out++ = static_cast<int16_t>(VoiceSample(Filter(*in++ * gain, a, b, &w,
                                                       &q)));
    };
    for (size_t i = size >> 2; i; --i) { next(); next(); next(); next(); }
    for (size &= 3; size; --size) next();
    c.w = w;
    c.q = q;
  }

  /* Both outputs, gains at rest. AUX is kRawFrames after OUT. */
  __attribute__((noinline)) void Two(const float* in, int16_t* out,
                                     size_t size, int32_t aux_mix) {
    const float a = a_;
    const float b = b_;
    const float gain = channel_[0].level;
    const float gain2 = channel_[1].level;
    const int32_t out_mix = 32767 - aux_mix;
    float w = channel_[0].w;
    float q = channel_[0].q;
    float w2 = channel_[1].w;
    float q2 = channel_[1].q;
    auto next = [&]() __attribute__((always_inline)) {
      int32_t x = VoiceSample(Filter(*in * gain, a, b, &w, &q)) * out_mix;
      x += VoiceSample(Filter(in[kRawFrames] * gain2, a, b, &w2, &q2)) *
          aux_mix;
      ++in;
      *out++ = static_cast<int16_t>(x >> 15);
    };
    for (size_t i = size >> 2; i; --i) { next(); next(); next(); next(); }
    for (size &= 3; size; --size) next();
    channel_[0].w = w;
    channel_[0].q = q;
    channel_[1].w = w2;
    channel_[1].q = q2;
  }

  /* One output while its gain moves: `size` frames of the chunk, of which
   * `left` were still to come. With `mix`, `out` holds the other output and
   * the result is their weighted sum. */
  __attribute__((noinline)) void Moving(int channel, const float* in,
                                        int16_t* out, size_t size, size_t left,
                                        bool mix, int32_t aux_mix) {
    Channel& c = channel_[channel];
    const float step = (c.target - c.gain) / static_cast<float>(left);
    float gain = c.gain;
    for (size_t i = 0; i < size; ++i) {
      gain += step;
      int32_t x = VoiceSample(Filter(in[i] * gain * c.scale, a_, b_, &c.w,
                                     &c.q));
      if (mix) x = (out[i] * (32767 - aux_mix) + x * aux_mix) >> 15;
      out[i] = static_cast<int16_t>(x);
    }
    c.gain = size == left ? c.target : gain;
  }

 private:
  static inline __attribute__((always_inline)) float Filter(
      float x, float a, float b, float* w1, float* q1) {
#pragma clang fp reassociate(off)
    const float w = (x - a * *w1) - b * *q1;
    const float q = w + *w1;
    const float y = q + *q1;
    *w1 = w;
    *q1 = q;
    return y;
  }

  struct Channel { float w, q, gain, target, scale, level; };
  float frequency_, g_;
  float b0_, a_, b_;
  Channel channel_[2];
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_OUTPUT_GATE_H_
