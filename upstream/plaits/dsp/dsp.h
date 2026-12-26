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
// Utility DSP routines.

#ifndef PLAITS_DSP_DSP_H_
#define PLAITS_DSP_DSP_H_

/* Experimental host/target aliasing hint. Production callers provide drum
 * output buffers disjoint from the engine object and from each other. */
#define PLAITS_RENDER_OUT_RESTRICT __restrict__

#include "stmlib/stmlib.h"
#include "plaits_config.h"

namespace plaits {
  
/* Every Plaits translation unit must receive the same source-rate definition.
 * Native-rate profiles render without a source-rate converter; lower-rate
 * profiles retain their explicit selectors. */
#ifndef PLAITS_INTERNAL_SAMPLE_RATE
#define PLAITS_INTERNAL_SAMPLE_RATE 44100
#endif
#ifndef FM1_PLAITS_RENDER_CHUNK24_MODEL_MASK
#define FM1_PLAITS_RENDER_CHUNK24_MODEL_MASK 0x00001000u
#endif
#ifndef FM1_MODAL20_RENDER_CHUNK24
#define FM1_MODAL20_RENDER_CHUNK24 1
#endif
#if 0 || FM1_PLAITS_RENDER_CHUNK24_MODEL_MASK || \
    FM1_MODAL20_RENDER_CHUNK24
#define PLAITS_USE_RENDER_CHUNK24 1
#else
#define PLAITS_USE_RENDER_CHUNK24 0
#endif

#if PLAITS_INTERNAL_SAMPLE_RATE != 32000 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 38400 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 44100 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 48000
#error "Plaits adapters currently support only 32 kHz, 38.4 kHz, 44.1 kHz, and 48 kHz source rates"
#endif
#if 1 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 32000 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 38400 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 44100 && \
    PLAITS_INTERNAL_SAMPLE_RATE != 48000
#error "FM1_PLAITS_RATE_TIME_CALIBRATION requires a calibrated source rate"
#endif

static const uint32_t kSampleRateHz = PLAITS_INTERNAL_SAMPLE_RATE;
static const float kSampleRate = static_cast<float>(kSampleRateHz);

// There is no proper PLL for I2S, only a divider on the system clock to derive
// the bit clock.
// The division ratio is set to 47 (23 EVEN, 1 ODD) by the ST libraries.
//
// Bit clock = 72000000 / 47 = 1531.91 kHz
// Frame clock = Bit clock / 32 = 47872.34 Hz
//
// That's only 4.6 cts of error, but we care!

/* The legacy correction below is specific to the original STM32 board's
 * measured 47,872.34 Hz frame clock. Explicit 44.1 kHz and FM-1 native48
 * source profiles use their nominal source rates; their physical clocks are
 * measured separately. */
#if 1 || \
    (0 && 0)
static const float kCorrectedSampleRate = kSampleRate;
#else
static const float kCorrectedSampleRate =
    (47872.34f / 48000.0f) * kSampleRate;
#endif
const float a0 = (440.0f / 8.0f) / kCorrectedSampleRate;

// For finite DSP values where the sign of a zero tie does not matter.
// R3 has native min and max, but pi32v2-llvm lowers fminf and fmaxf to
// libm calls that the RAM callbacks cannot reach.
__attribute__((always_inline)) inline float FiniteMin(float a, float b) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __asm__("%0 = fmin(%1, %2)" : "=r"(a) : "r"(a), "r"(b));
  return a;
#else
  return b < a ? b : a;
#endif
}

__attribute__((always_inline)) inline float FiniteMax(float a, float b) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  __asm__("%0 = fmax(%1, %2)" : "=r"(a) : "r"(a), "r"(b));
  return a;
#else
  return b > a ? b : a;
#endif
}

__attribute__((always_inline)) inline float FiniteClamp(
    float x, float low, float high) {
  return FiniteMin(FiniteMax(x, low), high);
}

const size_t kMaxBlockSize = 24;
const size_t kBlockSize = 12;
// A 256-frame request spans at most 22 chunks, including its tail.
const size_t kMaxRunSize = 22 * kBlockSize;
// String interpolates over four-chunk runs, including on retriggers.
const size_t kStringRunSize = 4 * kBlockSize;

}  // namespace plaits

#endif  // PLAITS_DSP_DSP_H_
