// Copyright 2026 Aaron Grando.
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
// Straight stretches of a piecewise linear oscillator. With its controls held
// the output between two edges is a line, so a frame costs one addition.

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

// The value after n rounded additions of a positive increment. All of them
// add the same amount while the phase stays inside one binade: a tie can
// only change the parity, hence the amount, of the first one.
static inline __attribute__((noinline)) float AdvancePhase(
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

// Write, or add, (phase - base) * gain + offset for n frames from the given
// phase on. Returns the phase after them. The line restarts from the phase
// every twelve frames, which bounds the rounding of its additions.
template<bool add>
static __attribute__((noinline)) float RenderLine(
    float phase, float increment, float base, float gain, float offset,
    float* out, size_t n) {
  while (n) {
    float next = RoundedSum(phase, increment);
    const float step = RoundedSum(next, increment) - next;
    float value = (phase - base) * gain + offset;
    const float slope = step * gain;
    if (n >= 12) {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t i = 0; i < 12; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        out[i] = add ? out[i] + value : value;
        value += slope;
      }
      out += 12;
      n -= 12;
      const float end = next + step * 11.0f;
      if (!((FloatBits(phase) ^ FloatBits(end)) >> 23)) {
        phase = end;
      } else {
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
        for (size_t i = 0; i < 11; ++i) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
          next += increment;
        }
        phase = next;
      }
    } else {
      phase = next;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
      while (true) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        *out = add ? *out + value : value;
        ++out;
        value += slope;
        if (!--n) break;
        phase += increment;
      }
    }
  }
  return phase;
}

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_LINEAR_RUN_H_
