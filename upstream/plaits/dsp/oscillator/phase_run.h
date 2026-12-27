/* SPDX-License-Identifier: MIT
 *
 * Long phase advances for the two virtual analog models. */

#ifndef PLAITS_DSP_OSCILLATOR_PHASE_RUN_H_
#define PLAITS_DSP_OSCILLATOR_PHASE_RUN_H_

#include "plaits/dsp/oscillator/linear_run.h"

namespace plaits {

// AdvancePhase for a run that may cross binades below 1: one jump for each.
inline __attribute__((noinline)) float AdvanceRun(
    float phase, float increment, float per_increment, size_t n) {
  while (n >= 6) {
    const float first = RoundedSum(phase, increment);
    --n;
    if (!((FloatBits(phase) ^ FloatBits(first)) >> 23)) {
      const float step = RoundedSum(first, increment) - first;
      float top;  // Last float of the binade.
      const uint32_t bits = FloatBits(first) | 0x7fffffu;
      __builtin_memcpy(&top, &bits, sizeof(top));
      const float span = (top - first) * per_increment;
      const int32_t left = static_cast<int32_t>(n);
      int32_t steps = span < left ? static_cast<int32_t>(span) : left;
      phase = first + step * static_cast<float>(steps);
      // The rounded step can exceed the increment, by a lot when it is tiny.
      while (phase > top) {
        --steps;
        phase = first + step * static_cast<float>(steps);
      }
      n -= steps;
    } else {
      phase = first;
    }
  }
  while (n) {
    phase = RoundedSum(phase, increment);
    --n;
  }
  return phase;
}

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_PHASE_RUN_H_
