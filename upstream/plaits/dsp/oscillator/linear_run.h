/* SPDX-License-Identifier: MIT
 *
 * Phase and control helpers for piecewise linear oscillators. */

#ifndef PLAITS_DSP_OSCILLATOR_LINEAR_RUN_H_
#define PLAITS_DSP_OSCILLATOR_LINEAR_RUN_H_

#include "stmlib/stmlib.h"

namespace plaits {

enum RunMode { RUN_WRITE, RUN_ADD, RUN_SKIP };

static inline __attribute__((always_inline)) float RoundedSum(
    float a, float b) {
  a += b;
#if defined(__clang__)
  __asm__("" : "+r"(a));
#endif
  return a;
}

static inline __attribute__((always_inline)) uint32_t FloatBits(float x) {
  uint32_t bits;
  __builtin_memcpy(&bits, &x, sizeof(bits));
  return bits;
}

// Call f n times, unrolled. Counting whole passes down by one lets the
// device use its cheapest loop branch and needs no other loop variable.
template<int unroll, typename F>
static inline __attribute__((always_inline)) void Repeat(size_t n, F f) {
  for (size_t passes = n / unroll; passes; --passes) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (int i = 0; i < unroll; ++i) f();
#if defined(__clang__)
    __asm__("" : "+r"(passes));
#endif
  }
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  for (size_t left = n % unroll; left; --left) f();
}

// A stationary first step means every following addition stalls too.
// A tolerance on the target can instead freeze a slowly moving phase.
static inline __attribute__((always_inline)) bool RampHolds(
    float current, float target, size_t size) {
  const float first = current + (target - current) / static_cast<float>(size);
  return FloatBits(first) == FloatBits(current);
}

// The value after n rounded additions of a positive increment. All of them
// add the same amount while the phase stays inside one binade: a tie can
// only change the parity, hence the amount, of the first one.
static inline __attribute__((always_inline)) float AdvancePhase(
    float phase, float increment, size_t n) {
  if (n >= 6) {
    const float first = RoundedSum(phase, increment);
    const float step = RoundedSum(first, increment) - first;
    const float end = first + step *
        static_cast<float>(static_cast<int32_t>(n - 1));
    if (!((FloatBits(phase) ^ FloatBits(end)) >> 23)) return end;
  }
#if defined(__clang__)
#pragma clang loop unroll_count(4)
#endif
  while (n--) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    phase += increment;
  }
  return phase;
}

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_LINEAR_RUN_H_
