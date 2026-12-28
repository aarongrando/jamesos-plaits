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
  // A decay cannot raise the peak, so once it is at most one the second
  // group runs without a test or a divide until an attack passes one.
#define FM1_LIMIT_SCALE(x) "%[" x "] = %[" x "] * %[gain] (f)\n"
#define FM1_LIMIT_TRACK(s, k, fetch) \
      ".L" s k "%=:\n" \
      "%[e] = %[e] - %[peak] (f)" fetch "\n" \
      "ifs (%[e] > 0) goto .La" s k "%=\n" \
      "%[peak] += %[e] * %[decay] (f)\n"
#define FM1_LIMIT_OVER(k, x) \
      ".Lt" k "%=:\n" \
      "iff (%[peak] <= %[one]) goto .Lq" k "%=\n" \
      ".Ld" k "%=:\n" \
      "%[e] = %[one] / %[peak] (f)\n" \
      "%[" x "] = %[" x "] * %[e] (f)\n"
#define FM1_LIMIT_UNDER(k, x) ".Lq" k "%=:\n"
#define FM1_LIMIT_ATTACK(k) \
      ".Lao" k "%=:\n" \
      "%[peak] += %[e] * %[attack] (f)\n" \
      "goto .Lt" k "%=\n" \
      ".Lau" k "%=:\n" \
      "%[peak] += %[e] * %[attack] (f)\n" \
      "iff (%[peak] u> %[one]) goto .Ld" k "%=\n" \
      "goto .Lq" k "%=\n"
#define FM1_LIMIT_FRAME(s, body, k, x, y, scale) \
      FM1_LIMIT_TRACK(s, k, " #\n%[" y "] = [%[in]++=4]") \
      body(k, x) \
      scale \
      "%[" x "] = %[" x "] * %[level] (f)\n" \
      "%[e] = %[" y "] & 0x7FFFFFFF #\n" \
      "[%[out]++=4] = %[" x "]\n"
  // Only a group with a successor reads past its last frame.
#define FM1_LIMIT_GROUP(s, body, scale_x, scale_y) \
      ".Ln" s "%=:\n" \
      "%[y] = %[y] * %[level] (f) #\n" \
      "%[x] = [%[in]++=4]\n" \
      scale_x \
      "%[e] = %[x] & 0x7FFFFFFF #\n" \
      "[%[out]++=4] = %[y]\n" \
      FM1_LIMIT_FRAME(s, body, "8", "x", "y", scale_y) \
      FM1_LIMIT_FRAME(s, body, "7", "y", "x", scale_x) \
      FM1_LIMIT_FRAME(s, body, "6", "x", "y", scale_y) \
      FM1_LIMIT_FRAME(s, body, "5", "y", "x", scale_x) \
      FM1_LIMIT_FRAME(s, body, "4", "x", "y", scale_y) \
      FM1_LIMIT_FRAME(s, body, "3", "y", "x", scale_x) \
      FM1_LIMIT_FRAME(s, body, "2", "x", "y", scale_y) \
      FM1_LIMIT_TRACK(s, "1", "") \
      body("1", "y") \
      "if (--%[n] != 0) goto .Ln" s "%=\n"
  // Enter the first group at its remainder.
#define FM1_LIMIT_RUN(scale_x, scale_y) \
      "%[x] = [%[in]++=4]\n" \
      "%[r] = %[n] & 7\n" \
      scale_x \
      "%[n] = %[n] + 7\n" \
      "%[n] = %[n] >> 3\n" \
      "%[y] = %[x]\n" \
      "%[e] = %[x] & 0x7FFFFFFF\n" \
      "if (%[r] == 0) goto .Lo8%=\n" \
      "if (%[r] == 4) goto .Lo4%=\n" \
      "if (%[r] == 1) goto .Lo1%=\n" \
      "if (%[r] == 2) goto .Lo2%=\n" \
      "if (%[r] == 3) goto .Lo3%=\n" \
      "if (%[r] == 5) goto .Lo5%=\n" \
      "if (%[r] == 6) goto .Lo6%=\n" \
      "goto .Lo7%=\n" \
      FM1_LIMIT_GROUP("o", FM1_LIMIT_OVER, scale_x, scale_y) \
      "goto .Lend%=\n" \
      FM1_LIMIT_ATTACK("8") FM1_LIMIT_ATTACK("7") \
      FM1_LIMIT_ATTACK("6") FM1_LIMIT_ATTACK("5") \
      FM1_LIMIT_ATTACK("4") FM1_LIMIT_ATTACK("3") \
      FM1_LIMIT_ATTACK("2") FM1_LIMIT_ATTACK("1") \
      FM1_LIMIT_GROUP("u", FM1_LIMIT_UNDER, scale_x, scale_y) \
      ".Lend%=:\n" \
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
#undef FM1_LIMIT_GROUP
#undef FM1_LIMIT_FRAME
#undef FM1_LIMIT_ATTACK
#undef FM1_LIMIT_UNDER
#undef FM1_LIMIT_OVER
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

  // A gap between impulses is not necessarily silence. Even a filter
  // whose output rounds to zero can retain state for the next impulse.
  // Prove a complete four-frame cycle before skipping any updates.
  template<size_t size>
  __attribute__((noinline)) void ProcessParticles(
      const float* in, const float* aux, int16_t* out, int32_t mix,
      bool quiet) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    static_assert(size != 0 && size % 4 == 0, "whole AUX cycles");
    if (!quiet || !RepeatingAux(aux[0])) {
      Process<false>(in, aux, out, size, mix);
      return;
    }

    // Each clipped AUX sample is +1, including the converter's bias.
    // A zero mix gives OUT its full weight of 32768.
    Channel& c = channel_[0];
    float a = c.s1, b = c.s2;
    const int32_t weight = mix ? 32767 - mix : 32768;
#if defined(__clang__)
#pragma clang loop unroll_count(3)
#endif
    for (size_t left = size; left; --left) {
      const float lp = stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_LOW_PASS>(
          *in++ * c.gain, kR, g_, h_, a, b);
      *out++ = (VoiceSample(lp) * weight + mix) >> 15;
    }
    c.s1 = a;
    c.s2 = b;
  }

 private:
  static inline uint32_t Bits(float sample) {
    uint32_t bits;
    __builtin_memcpy(&bits, &sample, sizeof(bits));
    return bits;
  }

  inline __attribute__((always_inline)) bool RepeatingAux(float input) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    const Channel& c = channel_[1];
    float a = c.s1, b = c.s2;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (int i = 0; i < 4; ++i) {
      const float lp = stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_LOW_PASS>(
          input * c.gain, kR, g_, h_, a, b);
      if (!(lp > -1.0f && lp < 1.0f)) return false;
    }
    return Bits(a) == Bits(c.s1) && Bits(b) == Bits(c.s2);
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep the two integrator pairs live together. A multiply-accumulate rounds
  // its product before the sum, exactly as the two separate operations do.
  //   r0 groups left    r1 in     r2 aux    r3 out
  //   r4 increment      r5 signal           r6, r7 converted samples
  //   r8, r9 OUT's integrators              r10, r11 AUX's integrators
  //   r12 g             r13 kR              r14 h
  //   r15 packed OUT and AUX mix weights when both are used
  // Every register is used, so the gains wait on the stack. A load from there
  // may target any register and fits beside arithmetic.
  template<bool main_only>
  __attribute__((noinline)) void Steady(
      const float* in, const float* aux, int16_t* out, size_t size, int32_t mix) {
    if (main_only && (size & 1)) {
      // OUT alone converts two frames at a time. A steady gain adds a step
      // too small to change it, so the moving filter gives the same frame.
      Filter<true, false, false>(in++, out, 1, 0);
      Filter<true, true, false>(aux++, out++, 1, 0);
      --size;
    }
    if (!size) return;
    register size_t r0 __asm__("r0") = main_only ? size >> 1 : size;
    register const float* r1 __asm__("r1") = in;
    register const float* r2 __asm__("r2") = aux;
    register int16_t* r3 __asm__("r3") = out;
    register float r4 __asm__("r4") = channel_[0].gain;
    register float r5 __asm__("r5") = channel_[1].gain;
    register float r6 __asm__("r6");
    register float r8 __asm__("r8") = channel_[0].s1;
    register float r9 __asm__("r9") = channel_[0].s2;
    register float r10 __asm__("r10") = channel_[1].s1;
    register float r11 __asm__("r11") = channel_[1].s2;
    register float r12 __asm__("r12") = g_;
    register float r13 __asm__("r13") = kR;
    register float r14 __asm__("r14") = h_;

    // Keep the SVF operations in order. s1, s2 are one channel's integrators.
#define FM1_GATE_HIGH(s1, s2, h, first, second) \
        "r5 -= " s1 " * r13 (f)\n" \
        "r5 -= r12 * " s1 " (f)" first "\n" \
        "r5 = r5 - " s2 " (f)\n" \
        "r5 = " h " * r5 (f)" second "\n"
#define FM1_GATE_BAND(s1, load) \
        "r5 = r12 * r5 (f)" load "\n" \
        s1 " = " s1 " + r5 (f)\n" \
        "r4 = r12 * " s1 " (f)\n"
#define FM1_GATE_LOW(s1, s2, fetch, convert, load) \
        s1 " = r5 + " s1 " (f)" fetch "\n" \
        s2 " = " s2 " + r4 (f)\n" \
        convert \
        s2 " = r4 + " s2 " (f)" load "\n"
#define FM1_GATE_IN " #\nr5 = [r1++=4]"
#define FM1_GATE_AUX " #\nr5 = [r2++=4]"
#define FM1_GATE_GAIN(r) " #\n" r " = [sp+0]"
#define FM1_GATE_GAIN2(r) " #\n" r " = [sp+4]"
// Keep the ordinary 32-bit increments even when conversion hits INT_MAX.
#define FM1_GATE_ONE "r7 = r7 + 1\nr6 = r6 + 1\n"

    // Enter the first group at its remainder. Branch before finishing each
    // group so only frames with a successor fetch the next input.
    if (main_only) {
      // Convert two frames while the second AUX sample is in flight.
#define FM1_GATE_PAIR \
          "r5 = r6 * r5 (f)\n" \
          FM1_GATE_HIGH("r8", "r9", "r14", "", "") \
          FM1_GATE_BAND("r8", FM1_GATE_GAIN2("r6")) \
          FM1_GATE_LOW("r8", "r9", FM1_GATE_AUX, \
                       "r7 = ftoi(r9) (trunc)\n", "") \
          "r5 = r6 * r5 (f)" FM1_GATE_GAIN("r6") "\n" \
          FM1_GATE_HIGH("r10", "r11", "r14", "", "") \
          FM1_GATE_BAND("r10", "") \
          FM1_GATE_LOW("r10", "r11", FM1_GATE_IN, "", "") \
          "r5 = r6 * r5 (f)\n" \
          FM1_GATE_HIGH("r8", "r9", "r14", "", "") \
          FM1_GATE_BAND("r8", "") \
          FM1_GATE_LOW("r8", "r9", FM1_GATE_AUX, \
                       "r6 = ftoi(r9) (trunc)\n", FM1_GATE_GAIN2("r4")) \
          FM1_GATE_ONE \
          "r5 = r4 * r5 (f)\n" \
          "r7 = sat16(r7) (s)\n" \
          "r6 = sat16(r6) (s)\n" \
          FM1_GATE_HIGH("r10", "r11", "r14", " #\nh[r3++=2] = r7", \
                        " #\nh[r3++=2] = r6") \
          FM1_GATE_BAND("r10", FM1_GATE_GAIN("r6"))
#define FM1_GATE_NEXT FM1_GATE_LOW("r10", "r11", FM1_GATE_IN, "", "")
      __asm__ volatile(
          "[--sp] = {r5-r4}\n"
          "r7 = r0 & 3 #\n"
          "r5 = [r1++=4]\n"
          "r6 = r4\n"
          "r0 = r0 + 3\n"
          "r0 = r0 >> 2\n"
          "if (r7 == 0) goto .Lgate4%=\n"
          "if (r7 == 2) goto .Lgate2%=\n"
          "if (r7 == 1) goto .Lgate1%=\n"
          "goto .Lgate3%=\n"
          ".LgateNext%=:\n"
          FM1_GATE_NEXT ".Lgate4%=:\n" FM1_GATE_PAIR
          FM1_GATE_NEXT ".Lgate3%=:\n" FM1_GATE_PAIR
          FM1_GATE_NEXT ".Lgate2%=:\n" FM1_GATE_PAIR
          FM1_GATE_NEXT ".Lgate1%=:\n" FM1_GATE_PAIR
          "if (--r0 != 0) goto .LgateNext%=\n"
          FM1_GATE_LOW("r10", "r11", "", "", "")
          "sp += 8\n"
          : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5),
            "=&r"(r6), "+r"(r8), "+r"(r9), "+r"(r10), "+r"(r11)
          : "r"(r12), "r"(r13), "r"(r14)
          : "r7", "memory", "cc");
#undef FM1_GATE_NEXT
#undef FM1_GATE_PAIR
    } else {
      // The conversion of one frame overlaps the first half of the next OUT.
      // The clipped samples and both weights fit signed halves. The weights
      // sum to 32767, so two full-scale samples still fit the accumulator.
#define FM1_GATE_FRAME \
          FM1_GATE_BAND("r8", FM1_GATE_GAIN2("r6")) \
          FM1_GATE_LOW("r8", "r9", FM1_GATE_AUX, \
                       "r7 = ftoi(r9) (trunc)\n", "") \
          "r5 = r6 * r5 (f)\n" \
          FM1_GATE_HIGH("r10", "r11", "r14", "", "") \
          FM1_GATE_BAND("r10", "")
#define FM1_GATE_NEXT \
          FM1_GATE_LOW("r10", "r11", FM1_GATE_IN, \
                       "r6 = ftoi(r11) (trunc)\n", FM1_GATE_GAIN("r4")) \
          FM1_GATE_ONE \
          "r5 = r4 * r5 (f)\n" \
          "r7 = sat16(r7) (s)\n" \
          "r6 = sat16(r6) (s)\n" \
          "r5 -= r8 * r13 (f)\n" \
          "r7 = r7.l * r15.l (ssat)\n" \
          "r5 -= r12 * r8 (f)\n" \
          "r7 += r6.l * r15.h (ssat)\n" \
          "r5 = r5 - r9 (f)\n" \
          "r7 = r7 >> 15\n" \
          "r5 = r14 * r5 (f) #\nh[r3++=2] = r7\n"
      register int32_t r15 __asm__("r15") = (32767 - mix) | mix << 16;
      __asm__ volatile(
          "[--sp] = {r5-r4}\n"
          "r7 = r0 & 7 #\n"
          "r5 = [r1++=4]\n"
          "r0 = r0 + 7\n"
          "r0 = r0 >> 3\n"
          "r5 = r4 * r5 (f)\n"
          FM1_GATE_HIGH("r8", "r9", "r14", "", "")
          "if (r7 == 0) goto .Lgate8%=\n"
          "if (r7 == 4) goto .Lgate4%=\n"
          "if (r7 == 1) goto .Lgate1%=\n"
          "if (r7 == 2) goto .Lgate2%=\n"
          "if (r7 == 3) goto .Lgate3%=\n"
          "if (r7 == 5) goto .Lgate5%=\n"
          "if (r7 == 6) goto .Lgate6%=\n"
          "goto .Lgate7%=\n"
          ".LgateNext%=:\n"
          FM1_GATE_NEXT ".Lgate8%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate7%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate6%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate5%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate4%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate3%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate2%=:\n" FM1_GATE_FRAME
          FM1_GATE_NEXT ".Lgate1%=:\n" FM1_GATE_FRAME
          "if (--r0 != 0) goto .LgateNext%=\n"
          FM1_GATE_LOW("r10", "r11", "", "r6 = ftoi(r11) (trunc)\n", "")
          FM1_GATE_ONE
          "r7 = sat16(r7) (s)\n"
          "r6 = sat16(r6) (s)\n"
          "r7 = r7.l * r15.l (ssat)\n"
          "r7 += r6.l * r15.h (ssat)\n"
          "r7 = r7 >> 15\n"
          "h[r3++=2] = r7\n"
          "sp += 8\n"
          : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5),
            "=&r"(r6), "+r"(r8), "+r"(r9), "+r"(r10), "+r"(r11)
          : "r"(r12), "r"(r13), "r"(r14), "r"(r15)
          : "r7", "memory", "cc");
#undef FM1_GATE_NEXT
#undef FM1_GATE_FRAME
    }
#undef FM1_GATE_ONE
#undef FM1_GATE_GAIN2
#undef FM1_GATE_GAIN
#undef FM1_GATE_AUX
#undef FM1_GATE_IN
#undef FM1_GATE_LOW
#undef FM1_GATE_BAND
#undef FM1_GATE_HIGH
    channel_[0].s1 = r8;
    channel_[0].s2 = r9;
    channel_[1].s1 = r10;
    channel_[1].s2 = r11;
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
