/* SPDX-License-Identifier: MIT
 *
 * The output stage of Voice::RenderDirect: raw engine frames through the
 * limiter and the low-pass gate to 16 bits. OUT and AUX share the cutoff and
 * keep their own filter, gain and 16-bit clipping, as with LowPassGate.
 */
#ifndef PLAITS_DSP_FX_OUTPUT_GATE_H_
#define PLAITS_DSP_FX_OUTPUT_GATE_H_

#include "plaits/dsp/dsp.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"

namespace plaits {

inline __attribute__((always_inline)) int32_t VoiceSample(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  int32_t sample = 1 + static_cast<int32_t>(x);
  __asm__("%0 = sat16(%0) (s)" : "+r"(sample));
  return sample;
#else
  return stmlib::Clip16(1 + static_cast<int32_t>(x));
#endif
}

template<bool unity>
__attribute__((noinline)) float LimitInPlace(
    float peak, float pre_gain, float* in_out, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  if (!size) return peak;
  // Fetch the next frame beside this frame's error and store the last result
  // beside the next magnitude. x and y alternate between frames. A positive
  // error has positive bits, so its sign selects the attack or the decay.
  // Decays outnumber attacks by far. Only an attack leaves the line.
#define FM1_LIMIT_SCALE(x) "%[" x "] = %[" x "] * %[gain] (f)\n"
#define FM1_LIMIT_TRACK(k, x, fetch, scale) \
      "%[e] = %[e] - %[peak] (f)" fetch "\n" \
      "ifs (%[e] > 0) goto .Lattack" k "%=\n" \
      "%[e] = %[e] * %[decay] (f)\n" \
      ".Lpeak" k "%=:\n" \
      "%[peak] = %[peak] + %[e] (f)\n" \
      "iff (%[peak] u> %[one]) {\n" \
      "%[e] = %[one] / %[peak] (f)\n" \
      "%[" x "] = %[" x "] * %[e] (f)\n" \
      "}\n" \
      scale
#define FM1_LIMIT_ATTACK(k) \
      ".Lattack" k "%=:\n" \
      "%[e] = %[e] * %[attack] (f)\n" \
      "goto .Lpeak" k "%=\n"
#define FM1_LIMIT_FRAME(k, x, y, scale) \
      FM1_LIMIT_TRACK(k, x, " #\n%[" y "] = [%[in]++=4]", scale) \
      "%[" x "] = %[" x "] * %[level] (f)\n" \
      "%[e] = %[" y "] & 0x7FFFFFFF #\n" \
      "[%[out]++=4] = %[" x "]\n"
  // Enter the first group at its remainder. Only a group with a successor
  // reads past its last frame.
#define FM1_LIMIT_RUN(scale_x, scale_y) \
      "%[x] = [%[in]++=4]\n" \
      "%[r] = %[n] & 7\n" \
      scale_x \
      "%[n] = %[n] + 7\n" \
      "%[n] = %[n] >> 3\n" \
      "%[y] = %[x]\n" \
      "%[e] = %[x] & 0x7FFFFFFF\n" \
      "if (%[r] == 0) goto .Llimit8%=\n" \
      "if (%[r] == 4) goto .Llimit4%=\n" \
      "if (%[r] == 1) goto .Llimit1%=\n" \
      "if (%[r] == 2) goto .Llimit2%=\n" \
      "if (%[r] == 3) goto .Llimit3%=\n" \
      "if (%[r] == 5) goto .Llimit5%=\n" \
      "if (%[r] == 6) goto .Llimit6%=\n" \
      "goto .Llimit7%=\n" \
      FM1_LIMIT_ATTACK("8") FM1_LIMIT_ATTACK("7") \
      FM1_LIMIT_ATTACK("6") FM1_LIMIT_ATTACK("5") \
      FM1_LIMIT_ATTACK("4") FM1_LIMIT_ATTACK("3") \
      FM1_LIMIT_ATTACK("2") FM1_LIMIT_ATTACK("1") \
      ".LlimitNext%=:\n" \
      "%[y] = %[y] * %[level] (f) #\n" \
      "%[x] = [%[in]++=4]\n" \
      scale_x \
      "%[e] = %[x] & 0x7FFFFFFF #\n" \
      "[%[out]++=4] = %[y]\n" \
      ".Llimit8%=:\n" FM1_LIMIT_FRAME("8", "x", "y", scale_y) \
      ".Llimit7%=:\n" FM1_LIMIT_FRAME("7", "y", "x", scale_x) \
      ".Llimit6%=:\n" FM1_LIMIT_FRAME("6", "x", "y", scale_y) \
      ".Llimit5%=:\n" FM1_LIMIT_FRAME("5", "y", "x", scale_x) \
      ".Llimit4%=:\n" FM1_LIMIT_FRAME("4", "x", "y", scale_y) \
      ".Llimit3%=:\n" FM1_LIMIT_FRAME("3", "y", "x", scale_x) \
      ".Llimit2%=:\n" FM1_LIMIT_FRAME("2", "x", "y", scale_y) \
      ".Llimit1%=:\n" FM1_LIMIT_TRACK("1", "y", "", "") \
      "if (--%[n] != 0) goto .LlimitNext%=\n" \
      "%[y] = %[y] * %[level] (f)\n" \
      "[%[out]] = %[y]\n"
#define FM1_LIMIT_ARGS \
      : [peak] "+&r"(peak), [in] "+&w"(in_out), [out] "+&w"(out), \
        [n] "+&r"(size), [x] "=&w"(x), [y] "=&w"(y), [e] "=&r"(e), \
        [r] "=&r"(r) \
      : [attack] "r"(0.05f), [decay] "r"(0.00002f), [one] "r"(1.0f), \
        [level] "r"(0.8f)
  float* out = in_out;
  float x, y, e;
  size_t r;
  if (unity) {
    __asm__ volatile(FM1_LIMIT_RUN("", "")
        FM1_LIMIT_ARGS : "memory", "cc");
  } else {
    __asm__ volatile(FM1_LIMIT_RUN(FM1_LIMIT_SCALE("x"), FM1_LIMIT_SCALE("y"))
        FM1_LIMIT_ARGS, [gain] "r"(pre_gain) : "memory", "cc");
  }
#undef FM1_LIMIT_ARGS
#undef FM1_LIMIT_RUN
#undef FM1_LIMIT_FRAME
#undef FM1_LIMIT_ATTACK
#undef FM1_LIMIT_TRACK
#undef FM1_LIMIT_SCALE
  return peak;
#else
  auto next = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
    const float s = unity ? *in_out : *in_out * pre_gain;
    const float error = __builtin_fabsf(s) - peak;
    peak += (error > 0.0f ? 0.05f : 0.00002f) * error;
    *in_out++ = s * (peak <= 1.0f ? 1.0f : 1.0f / peak) * 0.8f;
  };
  for (size_t i = size >> 3; i; --i) {
    next(); next(); next(); next();
    next(); next(); next(); next();
  }
  for (size &= 7; size; --size) next();
  return peak;
#endif
}

class OutputGate {
 public:
  void Init() {
    frequency_ = -1.0f;
    channel_[0] = channel_[1] = {};
  }

  void set_frequency(float frequency) {
    if (frequency == frequency_) return;
    frequency_ = frequency;
    g_ = stmlib::OnePole::tan<stmlib::FREQUENCY_DIRTY>(frequency);
    h_ = 1.0f / (1.0f + kR * g_ + g_ * g_);
  }

  // Keep the increment across requests that split a block. Plaits carries
  // the last interpolated gain into the next block, including its rounding.
  bool set_gain(int channel, float target, size_t size) {
    Channel& c = channel_[channel];
    c.step = (target - c.gain) / static_cast<float>(size);
    return c.gain + c.step != c.gain;
  }

  // Both channels retain the original SVF integrators. Changing the cutoff
  // at low levels amplifies roundoff in a direct-form filter.
  // OUT alone can skip AUX conversion, but its filter must still advance.
  template<bool moving, bool main_only = false>
  inline __attribute__((always_inline)) void Process(
      const float* in, const float* aux, int16_t* out, size_t size, int32_t aux_mix) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (!moving) {
      if (main_only || !aux_mix) {
        Steady<true>(in, aux, out, size, 0);
      } else {
        Steady<false>(in, aux, out, size, aux_mix);
      }
      return;
    }
#endif
    // The separate passes keep one channel's integrators and coefficients
    // in registers. The destination holds the exact clipped OUT intermediate.
    Filter<moving, false, false>(in, out, size, 0);
    Filter<moving, true, main_only>(aux, out, size, aux_mix);
  }

 private:
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep the two integrator pairs live together and mix the clipped samples
  // before storing. r4 carries OUT across the AUX filter. The three scratch
  // registers hold kR * s1, gain and input respectively at each frame entry.
  template<bool main_only>
  __attribute__((noinline)) void Steady(
      const float* in, const float* aux, int16_t* out, size_t size, int32_t mix) {
    if (!size) return;
    static_assert(__builtin_offsetof(OutputGate, g_) == 4 &&
                  __builtin_offsetof(OutputGate, h_) == 8 &&
                  __builtin_offsetof(OutputGate, channel_[0].gain) == 20 &&
                  __builtin_offsetof(OutputGate, channel_[1].gain) == 36,
                  "R3 gate coefficients");
    float a = channel_[0].s1, b = channel_[0].s2;
    float c = channel_[1].s1, d = channel_[1].s2;
    const int32_t weight = 32767 - mix;

    // Keep the SVF operations in order. Pairing coefficient loads with
    // arithmetic leaves room for both states and the clipped OUT sample.
    // a, b are OUT's integrators and c, d are AUX's.
#define FM1_GATE_PAIR(weight_out) \
        "r6 = r5 * r6 (f) #\n" \
        "%[g] = [%[self]+4]\n" \
        "r6 = r6 - r4 (f)\n" \
        "r4 = %[g] * %[a] (f)\n" \
        "r6 = r6 - r4 (f) #\n" \
        "r5 = [%[self]+8]\n" \
        "r6 = r6 - %[b] (f)\n" \
        "r6 = r5 * r6 (f)\n" \
        "r6 = %[g] * r6 (f)\n" \
        "%[a] = %[a] + r6 (f)\n" \
        "r5 = %[g] * %[a] (f)\n" \
        "%[a] = r6 + %[a] (f) #\n" \
        "r6 = [%[aux]++=4]\n" \
        "%[b] = %[b] + r5 (f)\n" \
        "r4 = ftoi(%[b]) (trunc)\n" \
        "%[b] = r5 + %[b] (f) #\n" \
        "r5 = [%[self]+36]\n" \
        "r4 = r4 + 1\n" \
        "r4 = sat16(r4) (s)\n" \
        weight_out \
        "r6 = r5 * r6 (f)\n" \
        "r5 = %[c] * %[r] (f)\n" \
        "r6 = r6 - r5 (f)\n" \
        "r5 = %[g] * %[c] (f)\n" \
        "r6 = r6 - r5 (f) #\n" \
        "r5 = [%[self]+8]\n" \
        "r6 = r6 - %[d] (f)\n" \
        "r6 = r5 * r6 (f)\n" \
        "r6 = %[g] * r6 (f)\n" \
        "%[c] = %[c] + r6 (f)\n" \
        "r5 = %[g] * %[c] (f)\n"
    // The clipped samples and both weights fit signed halves. The weights
    // sum to 32767, so even two full-scale samples fit the accumulator.
#define FM1_GATE_MIX \
        FM1_GATE_PAIR("r4 = r4.l * %[weight].l (ssat)\n") \
        "%[c] = r6 + %[c] (f)\n" \
        "%[d] = %[d] + r5 (f)\n" \
        "r6 = ftoi(%[d]) (trunc)\n" \
        "%[d] = r5 + %[d] (f)\n" \
        "r6 = r6 + 1\n" \
        "r6 = sat16(r6) (s)\n"
#define FM1_GATE_MIX_END(next, gain) \
        "r4 += r6.l * %[mix].l (ssat)" gain "\n" \
        "r4 = r4 >> 15" next "\n"
#define FM1_GATE_MAIN FM1_GATE_PAIR("")
#define FM1_GATE_MAIN_END(next, gain) \
        "%[c] = r6 + %[c] (f)" next "\n" \
        "%[d] = %[d] + r5 (f)\n" \
        "%[d] = r5 + %[d] (f)" gain "\n"
#define FM1_GATE_NEXT(finish) \
        finish(" #\nr6 = [%[in]++=4]", " #\nr5 = [%[self]+20]") \
        "r4 = %[a] * %[r] (f) #\n" \
        "h[%[out]++=2] = r4\n"

    // Enter the first group at its remainder. Branch before finishing each
    // group so only frames with a successor fetch the next input and gain.
    // The store reads the old r4 while its partner computes the new one.
#define FM1_GATE_RUN(frame, finish) \
        "%[g] = %[n] & 7 #\n" \
        "r5 = [%[self]+20]\n" \
        "%[n] = %[n] + 7 #\n" \
        "r6 = [%[in]++=4]\n" \
        "%[n] = %[n] >> 3\n" \
        "r4 = %[a] * %[r] (f)\n" \
        "if (%[g] == 0) goto .Lgate8%=\n" \
        "if (%[g] == 4) goto .Lgate4%=\n" \
        "if (%[g] == 1) goto .Lgate1%=\n" \
        "if (%[g] == 2) goto .Lgate2%=\n" \
        "if (%[g] == 3) goto .Lgate3%=\n" \
        "if (%[g] == 5) goto .Lgate5%=\n" \
        "if (%[g] == 6) goto .Lgate6%=\n" \
        "if (%[g] == 7) goto .Lgate7%=\n" \
        ".LgateNext%=:\n" \
        FM1_GATE_NEXT(finish) ".Lgate8%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate7%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate6%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate5%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate4%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate3%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate2%=:\n" frame \
        FM1_GATE_NEXT(finish) ".Lgate1%=:\n" frame \
        "if (--%[n] != 0) goto .LgateNext%=\n" \
        finish("", "") \
        "h[%[out]++=2] = r4\n"
#define FM1_GATE_ARGS \
        : [in] "+&w"(in), [aux] "+&w"(aux), [out] "+&w"(out), \
          [a] "+&r"(a), [b] "+&r"(b), [c] "+&r"(c), [d] "+&r"(d), \
          [n] "+&r"(size), [g] "=&w"(g) \
        : [self] "w"(this), [r] "r"(kR)
    float g;
    if (main_only) {
      __asm__ volatile(FM1_GATE_RUN(FM1_GATE_MAIN, FM1_GATE_MAIN_END)
          FM1_GATE_ARGS
          : "r4", "r5", "r6", "memory", "cc");
    } else {
      __asm__ volatile(FM1_GATE_RUN(FM1_GATE_MIX, FM1_GATE_MIX_END)
          FM1_GATE_ARGS, [weight] "r"(weight), [mix] "r"(mix)
          : "r4", "r5", "r6", "memory", "cc");
    }
#undef FM1_GATE_ARGS
#undef FM1_GATE_RUN
#undef FM1_GATE_MAIN_END
#undef FM1_GATE_MAIN
#undef FM1_GATE_MIX_END
#undef FM1_GATE_MIX
#undef FM1_GATE_NEXT
#undef FM1_GATE_PAIR
    channel_[0].s1 = a;
    channel_[0].s2 = b;
    channel_[1].s1 = c;
    channel_[1].s2 = d;
  }
#endif

  template<bool moving, bool second, bool silent>
  __attribute__((noinline)) void Filter(
      const float* in, int16_t* out, size_t size, int32_t aux_mix) {
    const float g = g_;
    const float h = h_;
    const int32_t out_mix = aux_mix ? 32767 - aux_mix : 32768;
    Channel c = channel_[second];
    auto next = [&]() __attribute__((always_inline)) {
      if (moving) c.gain += c.step;
      const float x = stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_LOW_PASS>(
          *in++ * c.gain, kR, g, h, c.s1, c.s2);
      if (!silent) {
        *out = second ? (*out * out_mix + VoiceSample(x) * aux_mix) >> 15
                      : VoiceSample(x);
        ++out;
      }
    };
    if (moving) {
      for (; size; --size) next();
    } else {
#if defined(__clang__)
      // The first pass stores only OUT. The second may also mix AUX.
#pragma clang loop unroll_count(second ? 8 : 16)
#endif
      for (; size; --size) next();
    }
    channel_[second] = c;
  }

  static constexpr float kR = 1.0f / 0.4f;
  struct Channel { float s1, s2, gain, step; };
  float frequency_, g_, h_;
  Channel channel_[2];
};

}  // namespace plaits

#endif  // PLAITS_DSP_FX_OUTPUT_GATE_H_
