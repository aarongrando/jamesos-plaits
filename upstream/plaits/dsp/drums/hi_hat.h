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
// 808 HH, with a few extra parameters to push things to the CY territory...
// The template parameter MetallicNoiseSource allows another kind of "metallic
// noise" to be used, for results which are more similar to KR-55 or FM hi-hats.

#ifndef PLAITS_DSP_DRUMS_HI_HAT_H_
#define PLAITS_DSP_DRUMS_HI_HAT_H_

/* Target-experiment only: exact binary32 results of the existing square-noise
 * sum conversion, multiply by 0.33f, then subtract 1.0f. */
#ifndef FM1_PLAITS_SQUARE_SUM_TABLE
#define FM1_PLAITS_SQUARE_SUM_TABLE 0
#endif
#if FM1_PLAITS_SQUARE_SUM_TABLE
#include "plaits_host.h"
#endif

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/drums/kit_random.h"
#include "plaits/dsp/oscillator/oscillator.h"

/* Device-only placement of the call-free 808 metallic-noise loop in RAM code.
 * HiHat::Render stays in XIP flash, beyond direct-call range of RAM, so
 * SquareNoise::Render reaches the RAM copy through a volatile member-function
 * pointer. */
#ifndef FM1_PLAITS_SQUARE_NOISE_RAM
#define FM1_PLAITS_SQUARE_NOISE_RAM 1
#endif
#if FM1_PLAITS_SQUARE_NOISE_RAM && defined(FM1_DEVICE)
#define FM1_PLAITS_SQUARE_NOISE_RAM_ACTIVE 1
#define FM1_PLAITS_SQUARE_NOISE_RAM_CODE \
  __attribute__((section(".ram_audio.plaits_drums"), noinline))
#else
#define FM1_PLAITS_SQUARE_NOISE_RAM_ACTIVE 0
#endif

// The ring modulator by pairs keeps the rounding order of the R3 build.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE && \
    FM1_PLAITS_HIHAT_RINGMOD_STEADY_SAW
#define FM1_PLAITS_HIHAT_RINGMOD_PAIRS 1
#else
#define FM1_PLAITS_HIHAT_RINGMOD_PAIRS 0
#endif

namespace plaits {

#if defined(FM1_PLAITS_HIHAT_STATS) && FM1_PLAITS_HIHAT_STATS
// Host test instrumentation only (tests/hihat_exact_harness.cc).
enum {
  HIHAT_STAT_RINGMOD_CHUNKS,
  HIHAT_STAT_RINGMOD_ALL_CONSTANT,
  HIHAT_STAT_RINGMOD_CONSTANT_PAIRS,
  HIHAT_STAT_RINGMOD_STEADY_SAWS,
  HIHAT_STAT_COUNT
};
static uint32_t g_hihat_stats[HIHAT_STAT_COUNT];
#define FM1_HIHAT_STAT(index, amount) (g_hihat_stats[index] += (amount))
#else
#define FM1_HIHAT_STAT(index, amount) ((void)0)
#endif

struct HiHatControlCoefficients {
  float envelope_decay;
  float cut_decay;
  float cutoff;
};

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
__attribute__((noinline)) inline void ClearRun(float* out, size_t size) {
  for (; size >= 12; size -= 12) {
#pragma clang loop unroll(full)
    for (size_t i = 0; i < 12; ++i) out[i] = 0.0f;
    out += 12;
  }
  while (__builtin_expect(size != 0, 0)) {
    *out++ = 0.0f;
    --size;
  }
}
#endif

// 808 style "metallic noise" with 6 square oscillators.
class SquareNoise {
 public:
  SquareNoise() { }
  ~SquareNoise() { }

  void Init() {
    std::fill(&phase_[0], &phase_[6], 0);
  }
    
#if FM1_PLAITS_SQUARE_SUM_TABLE
  static __attribute__((always_inline)) inline const uint32_t* SquareSums() {
    static const uint32_t kSquareSumBits[7] FM1_FAST_CONST = {
        0xbf800000u, 0xbf2b851eu, 0xbeae147au, 0xbc23d700u,
        0x3ea3d70cu, 0x3f266668u, 0x3f7ae148u
    };
    return kSquareSumBits;
  }
#endif

#if FM1_PLAITS_SQUARE_NOISE_RAM_ACTIVE
  typedef void (SquareNoise::*RenderRamFn)(
      float, float*, float*, float*, size_t);

  void Render(float f0, float* temp_1, float* temp_2, float* out, size_t size,
              bool in_blocks = false) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_PLAITS_SQUARE_SUM_TABLE
    if (f0 < 0.049f && f0 > 1.0e-6f && size && size % 6 == 0) {
      if (!in_blocks) ClearRun(temp_1, size);
      RenderEdges(f0, temp_1, out, size);
      return;
    }
#endif
    RenderRamFn volatile render = &SquareNoise::RenderRam;
    const RenderRamFn render_fn = render;
    (this->*render_fn)(f0, temp_1, temp_2, out, size);
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_PLAITS_SQUARE_SUM_TABLE
  // At low pitch the squares rarely change. Mark their edges in a silent
  // buffer, then sum the marks. The phases are integers, so every edge falls
  // on the sample where the accumulator itself would cross. The marks stay.
  __attribute__((noinline)) void RenderEdges(
      float f0, float* silence, float* out, size_t size) {
    static const float ratios[6] = {
        1.0f, 1.304f, 1.466f, 1.787f, 1.932f, 2.536f
    };
    typedef int32_t __attribute__((may_alias)) Mark;
    Mark* marks = reinterpret_cast<Mark*>(silence);
    Mark* sum = reinterpret_cast<Mark*>(out);
    int32_t high = 0;
#pragma clang loop unroll(disable)
    for (int i = 0; i < 6; ++i) {
      const uint32_t half = 0x7fffffffu;
      const uint32_t increment =
          static_cast<uint32_t>(f0 * ratios[i] * 4294967296.0f);
      const uint32_t start = phase_[i];
      phase_[i] = start + increment * size;
      const int32_t level = start >> 31;
      high += level;
      int32_t mark = 1 - 2 * level;
      // Whole steps left before the next edge, here and after any edge.
      uint32_t phase = start & half;
      int32_t position = (half - phase) / increment;
      phase += position * increment;
      const int32_t steps = half / increment;
      const uint32_t span = steps * increment + increment - half - 1;
      while (position < static_cast<int32_t>(size)) {
        marks[position] += mark;
        mark = -mark;
        phase += span;
        position += steps + 1;
        if (phase > half) {
          phase -= increment;
          --position;
        }
      }
    }
    const uint32_t* sums = SquareSums();
    KeepValue(sums);
    do {
      int32_t change = marks[0];
#pragma clang loop unroll(full)
      for (int i = 0; i < 6; ++i) {
        high += change;
        if (i != 5) change = marks[i + 1];
        const uint32_t value = sums[high];
        sum[i] = value;
      }
      sum += 6;
      marks += 6;
      size -= 6;
    } while (size);
  }
#endif

  // Ordinary inline helpers do not inline into another section on this
  // compiler; keep the original body as an always_inline member.
  FM1_PLAITS_SQUARE_NOISE_RAM_CODE void RenderRam(
      float f0, float* temp_1, float* temp_2, float* out, size_t size) {
    RenderBody(f0, temp_1, temp_2, out, size);
  }

  __attribute__((always_inline)) inline void RenderBody(
#else
  void Render(
#endif
      float f0, float* temp_1, float* temp_2, float* out, size_t size,
      bool in_blocks = false) {
    const float ratios[6] = {
        // Nominal f0: 414 Hz
        1.0f, 1.304f, 1.466f, 1.787f, 1.932f, 2.536f
    };
  
    uint32_t increment[6];
    uint32_t phase[6];
    for (int i = 0; i < 6; ++i) {
      float f = f0 * ratios[i];
      f = FiniteMin(f, 0.499f);
      increment[i] = static_cast<uint32_t>(f * 4294967296.0f);
      phase[i] = phase_[i];
    }

#if FM1_PLAITS_SQUARE_SUM_TABLE && \
    defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    const uint32_t* sums = SquareSums();
    KeepValue(sums);
#elif FM1_PLAITS_SQUARE_SUM_TABLE
    const uint32_t* const sums = SquareSums();
#endif
    while (size--) {
      phase[0] += increment[0];
      phase[1] += increment[1];
      phase[2] += increment[2];
      phase[3] += increment[3];
      phase[4] += increment[4];
      phase[5] += increment[5];
      uint32_t noise = 0;
      noise += (phase[0] >> 31);
      noise += (phase[1] >> 31);
      noise += (phase[2] >> 31);
      noise += (phase[3] >> 31);
      noise += (phase[4] >> 31);
      noise += (phase[5] >> 31);
#if FM1_PLAITS_SQUARE_SUM_TABLE
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Form the word index once. Otherwise R3 scales each bit to a
      // byte offset separately, adding six masks in the phase loop.
      __asm__ volatile("" : "+r"(noise));
#endif
      float value;
      __builtin_memcpy(&value, &sums[noise], sizeof(value));
      *out++ = value;
#else
      *out++ = 0.33f * static_cast<float>(noise) - 1.0f;
#endif
    }
  
    for (int i = 0; i < 6; ++i) {
      phase_[i] = phase[i];
    }
  }

  struct SavedState { uint32_t phase[6]; };

  void SaveState(SavedState* dest) const {
    std::copy(&phase_[0], &phase_[6], &dest->phase[0]);
  }

  void RestoreState(const SavedState& src) {
    std::copy(&src.phase[0], &src.phase[6], &phase_[0]);
  }

 private:
  uint32_t phase_[6];

  DISALLOW_COPY_AND_ASSIGN(SquareNoise);
};

class RingModNoise {
 public:
  RingModNoise() { }
  ~RingModNoise() { }

  PLAITS_COLD_INIT_ATTR void Init() {
    for (int i = 0; i < 6; ++i) {
      oscillator_[i].Init();
    }
  }
  
#if FM1_PLAITS_HIHAT_RINGMOD_PAIRS
  // Adds to the output.
  void Render(float f0, float* temp_1, float* temp_2, float* out, size_t size,
              bool in_blocks = false) {
#pragma clang fp reassociate(off)
    const float ratio = f0 / (0.01f + f0);
    static const float kPairs[3][2] = {
        { 200.0f / kSampleRate, 7530.0f / kSampleRate },
        { 510.0f / kSampleRate, 8075.0f / kSampleRate },
        { 730.0f / kSampleRate, 10500.0f / kSampleRate }
    };
#pragma clang loop unroll(disable)
    for (int i = 0; i < 3; ++i) {
      AddPair(&oscillator_[2 * i], kPairs[i][0] * ratio, kPairs[i][1] * ratio,
              in_blocks, out, size);
    }
  }
#else
  // Few squares have an edge within a short block, so longer runs are
  // still rendered block by block.
  void Render(float f0, float* temp_1, float* temp_2, float* out, size_t size,
              bool in_blocks = false) {
    do {
      const size_t n = in_blocks || size > kMaxBlockSize ? kBlockSize : size;
      RenderBlock(f0, temp_1, temp_2, out, n);
      out += n;
      size -= n;
    } while (size);
  }

  __attribute__((always_inline)) inline void RenderBlock(
      float f0, float* temp_1, float* temp_2, float* out, size_t size) {
    const float ratio = f0 / (0.01f + f0);
    const float f1a = 200.0f / kSampleRate * ratio;
    const float f1b = 7530.0f / kSampleRate * ratio;
    const float f2a = 510.0f / kSampleRate * ratio;
    const float f2b = 8075.0f / kSampleRate * ratio;
    const float f3a = 730.0f / kSampleRate * ratio;
    const float f3b = 10500.0f / kSampleRate * ratio;
    const float f[3][2] = { { f1a, f1b }, { f2a, f2b }, { f3a, f3b } };
#if !(FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE && \
      1)
    std::fill(&out[0], &out[size], 0.0f);
#endif

#if FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE
    // out = ((0 + q0 * w0) + q1 * w1) + q2 * w2, with q the squares and w the
    // saws. A square that holds one level L for the chunk gives q * w = L * w
    // exactly, so only its saw is rendered (by the unchanged saw code).
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // The square frequencies are at most 730 Hz, so even the full
    // kit block is shorter than one period.
    constexpr bool ring_square = 730u * kMaxBlockSize < kSampleRateHz;
#else
    constexpr bool ring_square = false;
#endif
    float level[3];
    bool constant[3];
    for (int i = 0; i < 3; ++i) {
      constant[i] = oscillator_[2 * i].TryConstantSquare<ring_square>(
          f[i][0], 0.5f, size, &level[i]);
    }
    FM1_HIHAT_STAT(HIHAT_STAT_RINGMOD_CHUNKS, 1u);
    FM1_HIHAT_STAT(HIHAT_STAT_RINGMOD_CONSTANT_PAIRS,
                   static_cast<uint32_t>(constant[0]) + constant[1] + constant[2]);
    const bool all_constant = constant[0] && constant[1] && constant[2];
    if (all_constant) FM1_HIHAT_STAT(HIHAT_STAT_RINGMOD_ALL_CONSTANT, 1u);
    if (ring_square || all_constant) {
      // For a square with an edge, apply its BLEP-corrected waveform
      // directly to its saw. This leaves a single ordered sum for all
      // three pairs and needs no separate square buffer.
      RenderSaw(&oscillator_[1], f[0][1], out, size);
      RenderSaw(&oscillator_[3], f[1][1], temp_1, size);
      RenderSaw(&oscillator_[5], f[2][1], temp_2, size);
      if (ring_square && !constant[0]) {
        oscillator_[0].ApplyRingSquare(f[0][0], out, size);
        level[0] = 1.0f;
      }
      if (ring_square && !constant[1]) {
        oscillator_[2].ApplyRingSquare(f[1][0], temp_1, size);
        level[1] = 1.0f;
      }
      if (ring_square && !constant[2]) {
        oscillator_[4].ApplyRingSquare(f[2][0], temp_2, size);
        level[2] = 1.0f;
      }
      const float level_0 = level[0];
      const float level_1 = level[1];
      const float level_2 = level[2];
      // Keep the rounded first sum opaque under the relaxed DSP flags.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
      for (size_t j = 0; j < size; ++j) {
        float pair = (0.0f + level_0 * out[j]) + level_1 * temp_1[j];
        __asm__ volatile("" : "+r"(pair));
        out[j] = pair + level_2 * temp_2[j];
      }
      return;
    }
    std::fill(&out[0], &out[size], 0.0f);
    for (int i = 0; i < 3; ++i) {
      if (constant[i]) {
        RenderSaw(&oscillator_[2 * i + 1], f[i][1], temp_2, size);
        const float level_i = level[i];
        for (size_t j = 0; j < size; ++j) {
          out[j] += level_i * temp_2[j];
        }
      } else {
        RenderPair(&oscillator_[2 * i], f[i], temp_1, temp_2, out, size);
      }
    }
#else
    for (int i = 0; i < 3; ++i) {
      RenderPair(&oscillator_[2 * i], f[i], temp_1, temp_2, out, size);
    }
#endif
  }

#endif

  struct SavedState { Oscillator::EdgeState oscillator[6]; };

  void SaveState(SavedState* dest) const {
    for (int i = 0; i < 6; ++i) {
      dest->oscillator[i] = oscillator_[i].edge_state();
    }
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    for (int i = 0; i < 6; ++i) {
      oscillator_[i].set_edge_state(src.oscillator[i]);
    }
  }

 private:
#if FM1_PLAITS_HIHAT_RINGMOD_PAIRS
  static const size_t kHalfBlock = kBlockSize / 2;

  // A saw whose values are all held at twice their size. The doubling is
  // exact and cancels in the BLEP position, and it makes the bipolar output
  // a single subtraction.
  struct Saw {
    float phase;
    float frequency;
    float next;

    __attribute__((always_inline)) inline float Next(float one, float two) {
#pragma clang fp reassociate(off)
      float sample = next;
      phase += frequency;
      next = phase;
      if (__builtin_expect(phase >= two, 0)) {
        phase -= two;
        // Use the actual ramp frequency even for a steady kit block.
        // Multiplying by the target reciprocal rounds the edge differently.
        const float t = phase / frequency;
        const float u = one - t;
        sample -= t * t;
        next = phase + u * u;
      }
      return sample - one;
    }
  };

  // Add the saw while its square holds one level, which only sets its sign.
  // The sign goes into the saw and its constants instead of every sample. No
  // output is -0, so the sign of a zero saw has no effect.
  static __attribute__((noinline)) void AddLevel(
      Saw* state, uint32_t sign, float* out, size_t half_blocks) {
    // A saw takes more than three steps to wrap again.
    static_assert(4.0f * 2.0f * 10500.0f < 2.0f * kSampleRateHz, "saw step");
    if (!half_blocks) return;
    static_assert(sizeof(Saw) == 12, "R3 saw layout");
    register Saw* saw __asm__("r0") = state;
    register uint32_t flip __asm__("r1") = sign;
    register float* o __asm__("r2") = out;
    register size_t left __asm__("r3") = half_blocks;
    // r8 is the step, r9 and r10 are 1 and 2, the end of the phase. Three
    // frames start from the phase in r11 or r12, and only the last phase is
    // compared, by its bits. In order, a sample is the last phase less one,
    // and at a wrap, with t = phase / step past it,
    //   sample -= t * t, the next sample = phase + (1 - t) * (1 - t),
    // which r15 carries over to the next three frames.
    __asm__ volatile(
        "r11 = [r0+0]\n"
        "r8 = [r0+4]\n"
        "r15 = [r0+8]\n"
        "r9 = 0x3F800000\n"
        "r10 = 0x40000000\n"
        "r4 = r11\n"
        "r11 = r11 ^ r1\n"
        "r8 = r8 ^ r1\n"
        "r9 = r9 ^ r1\n"
        "r10 = r10 ^ r1\n"
        "if (r4 == r15) goto .Lsaw0%=\n"
        "r15 = r15 ^ r1\n"
        "goto .Lcarry0%=\n"
        ".Lsaw0%=:\n"
        "r13 = r11 + r8 (f)\n"
        "r14 = r13 + r8 (f)\n"
        "r12 = r14 + r8 (f)\n"
        "if (r12 >= r10) goto .Lwrap0%=\n"
        ".Ladd0%=:\n"
        "r4 = r11 - r9 (f) #\n"
        "r5 = [r2+0]\n"
        "r4 = r5 + r4 (f)\n"
        "r6 = r13 - r9 (f) #\n"
        "r7 = [r2+4]\n"
        "r6 = r7 + r6 (f) #\n"
        "[r2+0] = r4\n"
        "r5 = r14 - r9 (f) #\n"
        "r7 = [r2+8]\n"
        "r7 = r7 + r5 (f) #\n"
        "[r2+4] = r6\n"
        "[r2+8] = r7\n"
        ".Lsaw1%=:\n"
        "r13 = r12 + r8 (f)\n"
        "r14 = r13 + r8 (f)\n"
        "r11 = r14 + r8 (f)\n"
        "if (r11 >= r10) goto .Lwrap1%=\n"
        ".Ladd1%=:\n"
        "r4 = r12 - r9 (f) #\n"
        "r5 = [r2+12]\n"
        "r4 = r5 + r4 (f)\n"
        "r6 = r13 - r9 (f) #\n"
        "r7 = [r2+16]\n"
        "r6 = r7 + r6 (f) #\n"
        "[r2+12] = r4\n"
        "r5 = r14 - r9 (f) #\n"
        "r7 = [r2+20]\n"
        "r7 = r7 + r5 (f) #\n"
        "[r2+16] = r6\n"
        "[r2+20] = r7\n"
        "r2 += 24\n"
        "if (--r3 != 0) goto .Lsaw0%=\n"
        "r15 = r11\n"
        "goto .Lend%=\n"
        ".Lwrap0%=:\n"
        "if (r13 >= r10) goto .Lfirst0%=\n"
        "if (r14 >= r10) goto .Lsecond0%=\n"
        "r12 = r12 - r10 (f)\n"
        "r4 = r12 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r14 = r14 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r15 = r12 + r6 (f)\n"
        "r4 = r11 - r9 (f) #\n"
        "r5 = [r2+0]\n"
        "r4 = r5 + r4 (f)\n"
        "r6 = r13 - r9 (f) #\n"
        "r7 = [r2+4]\n"
        "r6 = r7 + r6 (f) #\n"
        "[r2+0] = r4\n"
        "r5 = r14 - r9 (f) #\n"
        "r7 = [r2+8]\n"
        "r7 = r7 + r5 (f) #\n"
        "[r2+4] = r6\n"
        "[r2+8] = r7\n"
        ".Lcarry1%=:\n"
        "r13 = r12 + r8 (f)\n"
        "r14 = r13 + r8 (f)\n"
        "r11 = r14 + r8 (f)\n"
        "r12 = r15\n"
        "if (r0 != 0) goto .Ladd1%=\n"
        ".Lfirst0%=:\n"
        "r14 = r13 - r10 (f)\n"
        "r4 = r14 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r11 = r11 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r13 = r14 + r6 (f)\n"
        "r14 = r14 + r8 (f)\n"
        "r12 = r14 + r8 (f)\n"
        "if (r0 != 0) goto .Ladd0%=\n"
        ".Lsecond0%=:\n"
        "r15 = r14 - r10 (f)\n"
        "r4 = r15 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r13 = r13 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r14 = r15 + r6 (f)\n"
        "r12 = r15 + r8 (f)\n"
        "if (r0 != 0) goto .Ladd0%=\n"
        ".Lwrap1%=:\n"
        "if (r13 >= r10) goto .Lfirst1%=\n"
        "if (r14 >= r10) goto .Lsecond1%=\n"
        "r11 = r11 - r10 (f)\n"
        "r4 = r11 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r14 = r14 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r15 = r11 + r6 (f)\n"
        "r4 = r12 - r9 (f) #\n"
        "r5 = [r2+12]\n"
        "r4 = r5 + r4 (f)\n"
        "r6 = r13 - r9 (f) #\n"
        "r7 = [r2+16]\n"
        "r6 = r7 + r6 (f) #\n"
        "[r2+12] = r4\n"
        "r5 = r14 - r9 (f) #\n"
        "r7 = [r2+20]\n"
        "r7 = r7 + r5 (f) #\n"
        "[r2+16] = r6\n"
        "[r2+20] = r7\n"
        "r2 += 24\n"
        "r3 += -1\n"
        "if (r3 == 0) goto .Lend%=\n"
        ".Lcarry0%=:\n"
        "r13 = r11 + r8 (f)\n"
        "r14 = r13 + r8 (f)\n"
        "r12 = r14 + r8 (f)\n"
        "r11 = r15\n"
        "if (r0 != 0) goto .Ladd0%=\n"
        ".Lfirst1%=:\n"
        "r14 = r13 - r10 (f)\n"
        "r4 = r14 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r12 = r12 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r13 = r14 + r6 (f)\n"
        "r14 = r14 + r8 (f)\n"
        "r11 = r14 + r8 (f)\n"
        "if (r0 != 0) goto .Ladd1%=\n"
        ".Lsecond1%=:\n"
        "r15 = r14 - r10 (f)\n"
        "r4 = r15 / r8 (f)\n"
        "r5 = r4 ^ r1\n"
        "r6 = r9 - r5 (f)\n"
        "r5 = r5 * r4 (f)\n"
        "r7 = r6 ^ r1\n"
        "r13 = r13 - r5 (f)\n"
        "r6 = r6 * r7 (f)\n"
        "r14 = r15 + r6 (f)\n"
        "r11 = r15 + r8 (f)\n"
        "if (r0 != 0) goto .Ladd1%=\n"
        ".Lend%=:\n"
        "r11 = r11 ^ r1\n"
        "r15 = r15 ^ r1\n"
        // An exact wrap leaves +0, even after a negative half cycle.
        "r4 = 0\n"
        "r11 = r11 + r4 (f)\n"
        "[r0+0] = r11\n"
        "[r0+8] = r15\n"
        : "+r"(o), "+r"(left)
        : "r"(saw), "r"(flip)
        : "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r13",
          "r14", "r15", "memory", "cc");
  }

  // Add a square times a saw to the output, through a whole run. A run takes
  // the same steps as RenderBlock. Only the kit uses a true 24-frame
  // block. A voice run of that length still has two 12-frame ramps.
  static __attribute__((noinline)) void AddPair(
      Oscillator* pair, float square_f, float saw_f, bool in_blocks,
      float* out, size_t size) {
#pragma clang fp reassociate(off)
    Oscillator::EdgeState square = pair[0].edge_state();
    Oscillator::EdgeState edge = pair[1].edge_state();
    square_f = FiniteClamp(square_f, kMinFrequency, kMaxFrequency);
    saw_f = 2.0f * FiniteClamp(saw_f, kMinFrequency, kMaxFrequency);
    Saw saw = { 2.0f * edge.phase, 2.0f * edge.frequency,
                2.0f * edge.next_sample };
    float f = square.frequency;
    float phase = square.phase;
    float next = square.next_sample;
    bool high = square.high;
    while (size) {
      size_t n = in_blocks || size > kMaxBlockSize ? kBlockSize : size;
      const float frames = static_cast<float>(n);
      const float step = (square_f - f) / frames;
      const float saw_step = (saw_f - saw.frequency) / frames;
      const bool settled = n % kBlockSize == 0 && f + step == f &&
          saw.frequency + saw_step == saw.frequency;
      // Frequencies that rest over one block rest over all of its size.
      if (settled && in_blocks) n = size;
      size -= n;
      while (n) {
        if (settled && next == (high ? 1.0f : 0.0f)) {
          // Find how long the square stays at its level, to half a block.
          size_t level = 0;
          const float limit = high ? 1.0f : 0.5f;
          while (n) {
            // Take all the equal half blocks of this binade at once. The sum
            // and its multiples are exact. Only the quotient is rounded, at
            // most up to the half block that would reach the end. A lower
            // binade holds too few of them.
            float half_step = 0.0f;
            const float end = phase >= 0.125f
                ? BinadeStep(phase, f, &half_step) : 0.0f;
            if (end != 0.0f) {
              const int32_t most = static_cast<int32_t>(n / kHalfBlock);
              int32_t halves = std::min(
                  static_cast<int32_t>((end - phase) / half_step), most);
              float p = phase + static_cast<float>(halves) * half_step;
              if (p >= end) {
                p -= half_step;
                --halves;
              }
              phase = p;
              level += halves;
              n -= kHalfBlock * halves;
              // The next half block passes the end of the binade.
              if (end == limit || !n) break;
            }
            float p = phase;
#pragma clang loop unroll(full)
            for (size_t j = 0; j < kHalfBlock; ++j) p += f;
            if (!(p < limit)) break;
            phase = p;
            ++level;
            n -= kHalfBlock;
          }
          if (level) {
            AddLevel(&saw, high ? 0u : 0x80000000u, out, level);
            out += level * kHalfBlock;
            if (!n) break;
          }
        }
        size_t m = settled ? kHalfBlock : n;
        n -= m;
        // AddLevel takes the address of the ramp. Copy it for this loop.
        Saw ramp = saw;
        // A square that rests at its level up to here stays there while its
        // phase is below this limit.
        const auto rest_limit = [&]() __attribute__((always_inline)) {
          const float level = high ? 1.0f : 0.0f;
          return next == level ? (high ? 1.0f : 0.5f) : -1.0f;
        };
        float limit = rest_limit();
        do {
          f += step;
          phase += f;
          ramp.frequency += saw_step;
          if (__builtin_expect(phase < limit, 1)) {
            float value = ramp.Next(1.0f, 2.0f);
            uint32_t bits;
            __builtin_memcpy(&bits, &value, sizeof(bits));
            bits ^= high ? 0u : 0x80000000u;
            __builtin_memcpy(&value, &bits, sizeof(value));
            *out++ += value;
            continue;
          }
          // The edges of Oscillator::ApplyRingSquare.
          float sample = next;
          if (phase < 0.5f) {
            next = high ? 1.0f : 0.0f;
          } else if (__builtin_expect(phase >= 1.0f, 0)) {
            phase -= 1.0f;
            const float t = phase / f;
            sample -= stmlib::ThisBlepSample(t);
            next = -stmlib::NextBlepSample(t);
            high = false;
          } else if (!high) {
            const float t = (phase - 0.5f) / f;
            sample += stmlib::ThisBlepSample(t);
            next = 1.0f + stmlib::NextBlepSample(t);
            high = true;
          } else {
            next = 1.0f;
          }
          *out++ += ramp.Next(1.0f, 2.0f) * (2.0f * sample - 1.0f);
          limit = rest_limit();
        } while (--m);
        saw = ramp;
      }
    }
    square.phase = phase;
    square.next_sample = next;
    square.frequency = f;
    square.high = high;
    pair[0].set_edge_state(square);
    edge.phase = 0.5f * saw.phase;
    edge.next_sample = 0.5f * saw.next;
    edge.frequency = 0.5f * saw.frequency;
    pair[1].set_edge_state(edge);
  }

  // While a phase stays within one binade every rounded step is equal, so a
  // half block advances it by a fixed amount. The edges at 0.5 and 1 end binades
  // too. This finds the exact sum of kHalfBlock steps of v for a phase in the
  // same binade as p, and returns the end of that binade, or 0 if there is no
  // such sum. See Oscillator::AccumulateInBinade for the proof.
  static inline float BinadeStep(
      float p, float v, float* half_step) {
#pragma clang fp reassociate(off)
    uint32_t bits;
    __builtin_memcpy(&bits, &p, sizeof(bits));
    bits &= 0x7f800000u;
    float base;
    __builtin_memcpy(&base, &bits, sizeof(base));
    if (!(base >= 1.0e-30f) || !(v < base)) return 0.0f;
    const float w = (base + v) - base;
    // A tie rounds to even and depends on the phase.
    if (__builtin_fabsf(w - v) == base * 5.9604644775390625e-08f) return 0.0f;
    *half_step = static_cast<float>(kHalfBlock) * w;
    return base + base;
  }
#else
#if FM1_PLAITS_HIHAT_RINGMOD_CONSTANT_SQUARE && \
    1
  // The saw half of RenderPair.
  static void RenderSaw(
      Oscillator* osc,
      float f,
      float* out,
      size_t size) {
#if FM1_PLAITS_HIHAT_RINGMOD_STEADY_SAW
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    constexpr bool ring_saw = true;
#else
    constexpr bool ring_saw = false;
#endif
    if (osc->TrySteadySaw<ring_saw>(
            f, 0.5f, 0.0f, 0.0f, false, out, size)) {
      FM1_HIHAT_STAT(HIHAT_STAT_RINGMOD_STEADY_SAWS, 1u);
      return;
    }
#endif
    osc->Render<OSCILLATOR_SHAPE_SAW>(f, 0.5f, out, size);
  }
#endif

  void RenderPair(
      Oscillator* osc,
      const float* f,
      float* temp_1,
      float* temp_2,
      float* out,
      size_t size) {
    osc[0].Render<OSCILLATOR_SHAPE_SQUARE>(f[0], 0.5f, temp_1, size);
#if FM1_PLAITS_HIHAT_RINGMOD_STEADY_SAW
    RenderSaw(&osc[1], f[1], temp_2, size);
#else
    osc[1].Render<OSCILLATOR_SHAPE_SAW>(f[1], 0.5f, temp_2, size);
#endif
    while (size--) {
      *out++ += *temp_1++ * *temp_2++;
    }
  }
#endif

  Oscillator oscillator_[6];
  
  DISALLOW_COPY_AND_ASSIGN(RingModNoise);
};

#if FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// The band-pass also clears a buffer for the next oscillator. Both stages
// round g * hp before updating the filter, even for subnormal tails.
template<stmlib::FilterMode mode>
__attribute__((noinline)) inline void HatFilter(
    stmlib::Svf& filter, float* __restrict out, float* __restrict clear,
    size_t size) {
#pragma clang fp reassociate(off)
  float g = filter.g(), r = filter.r(), h = filter.h();
  float s1 = filter.history().s1, s2 = filter.history().s2;
  KeepValue(g, r, h);
  float zero = 0.0f;
  KeepValue(zero);
  const auto step = [&]() __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
    const float hp = (*out - r * s1 - g * s1 - s2) * h;
    const float d = g * hp;
    const float bp = d + s1;
    s1 = d + bp;
    if (mode == stmlib::FILTER_MODE_BAND_PASS) *clear++ = zero;
    const float t = g * bp;
    s2 = t + (t + s2);
    *out++ = mode == stmlib::FILTER_MODE_BAND_PASS ? bp : hp;
  };
  for (; size >= 12; size -= 12) {
#pragma clang loop unroll(full)
    for (int i = 0; i < 12; ++i) step();
  }
  while (__builtin_expect(size != 0, 0)) {
    step();
    --size;
  }
  filter.set_history({s1, s2});
}
#else
template<stmlib::FilterMode mode>
__attribute__((noinline)) inline void HatFilter(
    stmlib::Svf& filter, float* __restrict out, size_t size) {
  filter.ProcessLocalCoefficients<mode>(out, out, size);
}
#endif
#endif

// Both hats use the same clock step and take turns drawing from the
// same sequence. Keep it local across the whole run of blocks.
struct HatNoise {
  HatNoise(float f0, float amount)
      : mix(amount * amount),
        step(FiniteClamp(f0 * (16.0f + 16.0f * (1.0f - mix)), 0.0f, 0.5f)),
        rng(stmlib::Random::state()) { }

  const float mix;
  const float step;
  uint32_t rng;
};

class SwingVCA {
 public:
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The curve is evaluated at a quarter of its input. Dividing both terms
  // of the quotient by four is exact.
  __attribute__((always_inline)) SwingVCA()
      : low_gain_(0.1f * 0.25f), quarter_(0.25f), offset_(0.1f) {
    KeepValue(low_gain_, quarter_, offset_);
  }
  __attribute__((always_inline)) float operator()(float s, float gain) {
#pragma clang fp reassociate(off)
    s = FiniteMax(s, s * low_gain_);
    s = s / (quarter_ + __builtin_fabsf(s));
    return (s + offset_) * gain;
  }

 private:
  float low_gain_;
  float quarter_;
  float offset_;
#else
  float operator()(float s, float gain) {
   s = FiniteMax(s * 4.0f, s * 0.1f);
   s = s / (1.0f + __builtin_fabsf(s));
   return (s + 0.1f) * gain;
  }
#endif
};

class LinearVCA {
 public:
  float operator()(float s, float gain) {
   return s * gain;
  }
};

template<
    typename MetallicNoiseSource,
    typename VCA,
    bool resonance,
    bool two_stage_envelope>
class HiHat {
 public:
  typedef VCA Amplifier;
  template <typename, typename, bool, bool> friend class HiHat;

  HiHat() { }
  ~HiHat() { }

  PLAITS_COLD_INIT_ATTR void Init() {
    envelope_ = 0.0f;
    noise_clock_ = 0.0f;
    noise_sample_ = 0.0f;
    sustain_gain_ = 0.0f;

    metallic_noise_.Init();
    noise_coloration_svf_.Init();
    hpf_.Init();
  }
  
  void Render(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      const HiHatControlCoefficients& coefficients,
      float noisiness,
      float* temp_1,
      float* temp_2,
      float* out,
      size_t size) {
    if (!size) return;
    RenderMetal(
        sustain, trigger, accent, f0, tone, decay, coefficients, temp_1,
        temp_2, out, size);
    HatNoise noise(f0, noisiness);
    RenderNoise(sustain, accent, decay, coefficients, noise, out, size);
    stmlib::Random::Seed(noise.rng);
    RenderHighPass(out, size);
  }

  // The three steps of Render. The hats share a random sequence, which only
  // the second step draws from.
  void RenderMetal(
      bool sustain,
      bool trigger,
      float accent,
      float f0,
      float tone,
      float decay,
      const HiHatControlCoefficients& coefficients,
      float* temp_1,
      float* temp_2,
      float* out,
      size_t size,
      bool in_blocks = false,
      float* clear = nullptr) {
    // Not inlined into HiHatEngine::Render, so the engine's constant does
    // not reach here; drop the unreachable sustain VCA (plaits_config.h).
    sustain = false;
    if (trigger) {
      envelope_ = (1.5f + 0.5f * (1.0f - decay)) * (0.3f + 0.7f * accent);
    }

    // The engine pipelines the clears across its two hats. A standalone
    // hat has no previous band-pass to clear its ring modulator's output.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (!size) return;
#if FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS
    if (__builtin_expect(!clear, 0)) {
      ClearRun(out, size);
      if (in_blocks) ClearRun(temp_1, size);
      clear = temp_1;
    }
#else
    ClearRun(out, size);
    ClearRun(temp_1, size);
#endif
#endif
    metallic_noise_.Render(2.0f * f0, temp_1, temp_2, out, size, in_blocks);

    // The BPF and HPF share a cutoff and are always reset together.
    // Prepare both on a BPF cache miss, evaluating the tangent once.
    if (noise_coloration_svf_.set_f_q_if_changed<stmlib::FREQUENCY_ACCURATE>(
            coefficients.cutoff, resonance ? 3.0f + 3.0f * tone : 1.0f)) {
      hpf_.set_g_q(noise_coloration_svf_.g(), 0.5f);
    }
#if FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS && \
    defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    HatFilter<stmlib::FILTER_MODE_BAND_PASS>(
        noise_coloration_svf_, out, clear, size);
#elif FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS
    HatFilter<stmlib::FILTER_MODE_BAND_PASS>(noise_coloration_svf_, out, size);
#else
    noise_coloration_svf_.Process<stmlib::FILTER_MODE_BAND_PASS>(
        out, out, size);
#endif
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_PLAITS_HIHAT_LOCAL_STATE
  // RenderNoise for both hats at once. Their clocks have run together since
  // Init, so their noise changes on the same samples. The second hat draws
  // after the first has finished the block, so the number of draws has to be
  // known beforehand.
  template <typename Other>
  __attribute__((noinline)) void RenderNoisePair(
      Other& other, const HiHatControlCoefficients& coefficients,
      HatNoise& shared, float* __restrict out, float* __restrict aux,
      size_t size, size_t block) {
#pragma clang fp reassociate(off)
    static const uint32_t kSkip[13][2] = {
      { 1u, 0u },
      { 1664525u, 1013904223u },
      { 389569705u, 1196435762u },
      { 2940799637u, 3519870697u },
      { 158984081u, 2868466484u },
      { 2862450781u, 1649599747u },
      { 3211393721u, 2670642822u },
      { 1851289957u, 1476291629u },
      { 3934847009u, 2748932008u },
      { 2184914861u, 2180890343u },
      { 246739401u, 2498801434u },
      { 1948736821u, 3421909937u },
      { 2941245873u, 3167820124u }
    };
    static_assert(!two_stage_envelope, "the first hat has one decay");
    static_assert(sizeof(VCA) == sizeof(SwingVCA) &&
        !__is_same(VCA, typename Other::Amplifier), "the VCAs are built in");
    const float step = shared.step;
    const float advance = step * static_cast<float>(block);
    const float decay_a = coefficients.envelope_decay;
    // The assembly loads these by offset, next to float operations.
    struct {
      float step, one, noise_a, noise_b, low_gain, quarter, offset;
      uint32_t rng_a, rng_b, multiplier, increment;
      float word_scale, half;
    } data = {
      step, 1.0f, noise_sample_, other.noise_sample_, 0.1f * 0.25f, 0.25f,
      0.1f, 0u, 0u, 1664525u, 1013904223u, 1.0f / 4294967296.0f, 0.5f
    };
    // Clocks that start together stay together.
    uint32_t clock_a, clock_b;
    __builtin_memcpy(&clock_a, &noise_clock_, sizeof(clock_a));
    __builtin_memcpy(&clock_b, &other.noise_clock_, sizeof(clock_b));
    const bool together = clock_a == clock_b && block <= 24;
    const bool slow = decay_a >= 1.0f - 1.0f / 128.0f;
    float clock = noise_clock_, envelope_a = envelope_;
    float envelope_b = other.envelope_;
    uint32_t rng = shared.rng;
    for (; size; size -= block) {
      // Each step of the clock rounds by at most 2^-24. Away from a wrap
      // the count is certain.
      const float end = clock + advance;
      const int32_t draws = static_cast<int32_t>(end);
      const float rest = end - static_cast<float>(draws);
      const bool cut = !(envelope_b > 0.5f);
      // Above 5/8, a decay of at most 1/128 per sample cannot reach
      // the cut stage within 24 frames. Even the linear lower bound
      // (5/8) * (1 - 24/128) leaves ample room for rounding.
      if (together && rest > 1.0e-5f && rest < 1.0f - 1.0e-5f &&
          (cut || (slow && envelope_b > 0.625f))) {
        data.rng_a = rng;
        data.rng_b = rng * kSkip[draws][0] + kSkip[draws][1];
        register float* a __asm__("r0") = out;
        register float* b __asm__("r1") = aux;
        register void* constants __asm__("r2") = &data;
        register float phase __asm__("r8") = clock;
        register float gain_a __asm__("r9") = envelope_a;
        register float gain_b __asm__("r10") = envelope_b;
        register float mix __asm__("r11") = shared.mix;
        register float loss_a __asm__("r12") = decay_a;
        register float loss_b __asm__("r13") =
            cut ? coefficients.cut_decay : decay_a;
        register size_t n __asm__("r14") = block;
        // In order, for each hat x with its noise y and envelope e,
        //   x += (y - x) * mix, e *= decay.
        // The second hat gives x * e. The first one has the curve of
        // SwingVCA. Each # pairs a load or store with the operation before
        // it. A block enters the loop at its remainder.
        __asm__ volatile(
            "r3 = [r2+0]\n"
            "r4 = r14 & 3\n"
            "r14 = r14 + 3\n"
            "r14 = r14 >> 2\n"
            "if (r4 == 1) goto .Lone%=\n"
            "if (r4 == 2) goto .Ltwo%=\n"
            "if (r4 == 3) goto .Lthree%=\n"
            ".Lnoise%=:\n"
            "r8 = r8 + r3 (f) #\n"
            "r4 = [r2+4]\n"
            "r10 = r10 * r13 (f) #\n"
            "r5 = [r1+0]\n"
            "if (r8 >= r4) goto .Ldraw0%=\n"
            ".Ldrawn0%=:\n"
            "r9 = r9 * r12 (f) #\n"
            "r6 = [r2+12]\n"
            "r7 = r6 - r5 (f) #\n"
            "r3 = [r0+0]\n"
            "r7 = r7 * r11 (f) #\n"
            "r4 = [r2+8]\n"
            "r5 = r5 + r7 (f)\n"
            "r4 = r4 - r3 (f) #\n"
            "r6 = [r2+16]\n"
            "r5 = r5 * r10 (f)\n"
            "r4 = r4 * r11 (f) #\n"
            "[r1++=4] = r5\n"
            "r3 = r3 + r4 (f)\n"
            "r6 = r3 * r6 (f) #\n"
            "r7 = [r2+20]\n"
            "r3 = fmax(r3, r6)\n"
            "r15 = r3 & 0x7FFFFFFF\n"
            "r15 = r7 + r15 (f) #\n"
            "r4 = [r2+24]\n"
            "r3 = r3 / r15 (f)\n"
            "r4 = r3 + r4 (f) #\n"
            "r3 = [r2+0]\n"
            "r4 = r4 * r9 (f)\n"
            "[r0++=4] = r4\n"
            ".Lthree%=:\n"
            "r8 = r8 + r3 (f) #\n"
            "r4 = [r2+4]\n"
            "r10 = r10 * r13 (f) #\n"
            "r5 = [r1+0]\n"
            "if (r8 >= r4) goto .Ldraw1%=\n"
            ".Ldrawn1%=:\n"
            "r9 = r9 * r12 (f) #\n"
            "r6 = [r2+12]\n"
            "r7 = r6 - r5 (f) #\n"
            "r3 = [r0+0]\n"
            "r7 = r7 * r11 (f) #\n"
            "r4 = [r2+8]\n"
            "r5 = r5 + r7 (f)\n"
            "r4 = r4 - r3 (f) #\n"
            "r6 = [r2+16]\n"
            "r5 = r5 * r10 (f)\n"
            "r4 = r4 * r11 (f) #\n"
            "[r1++=4] = r5\n"
            "r3 = r3 + r4 (f)\n"
            "r6 = r3 * r6 (f) #\n"
            "r7 = [r2+20]\n"
            "r3 = fmax(r3, r6)\n"
            "r15 = r3 & 0x7FFFFFFF\n"
            "r15 = r7 + r15 (f) #\n"
            "r4 = [r2+24]\n"
            "r3 = r3 / r15 (f)\n"
            "r4 = r3 + r4 (f) #\n"
            "r3 = [r2+0]\n"
            "r4 = r4 * r9 (f)\n"
            "[r0++=4] = r4\n"
            ".Ltwo%=:\n"
            "r8 = r8 + r3 (f) #\n"
            "r4 = [r2+4]\n"
            "r10 = r10 * r13 (f) #\n"
            "r5 = [r1+0]\n"
            "if (r8 >= r4) goto .Ldraw2%=\n"
            ".Ldrawn2%=:\n"
            "r9 = r9 * r12 (f) #\n"
            "r6 = [r2+12]\n"
            "r7 = r6 - r5 (f) #\n"
            "r3 = [r0+0]\n"
            "r7 = r7 * r11 (f) #\n"
            "r4 = [r2+8]\n"
            "r5 = r5 + r7 (f)\n"
            "r4 = r4 - r3 (f) #\n"
            "r6 = [r2+16]\n"
            "r5 = r5 * r10 (f)\n"
            "r4 = r4 * r11 (f) #\n"
            "[r1++=4] = r5\n"
            "r3 = r3 + r4 (f)\n"
            "r6 = r3 * r6 (f) #\n"
            "r7 = [r2+20]\n"
            "r3 = fmax(r3, r6)\n"
            "r15 = r3 & 0x7FFFFFFF\n"
            "r15 = r7 + r15 (f) #\n"
            "r4 = [r2+24]\n"
            "r3 = r3 / r15 (f)\n"
            "r4 = r3 + r4 (f) #\n"
            "r3 = [r2+0]\n"
            "r4 = r4 * r9 (f)\n"
            "[r0++=4] = r4\n"
            ".Lone%=:\n"
            "r8 = r8 + r3 (f) #\n"
            "r4 = [r2+4]\n"
            "r10 = r10 * r13 (f) #\n"
            "r5 = [r1+0]\n"
            "if (r8 >= r4) goto .Ldraw3%=\n"
            ".Ldrawn3%=:\n"
            "r9 = r9 * r12 (f) #\n"
            "r6 = [r2+12]\n"
            "r7 = r6 - r5 (f) #\n"
            "r3 = [r0+0]\n"
            "r7 = r7 * r11 (f) #\n"
            "r4 = [r2+8]\n"
            "r5 = r5 + r7 (f)\n"
            "r4 = r4 - r3 (f) #\n"
            "r6 = [r2+16]\n"
            "r5 = r5 * r10 (f)\n"
            "r4 = r4 * r11 (f) #\n"
            "[r1++=4] = r5\n"
            "r3 = r3 + r4 (f)\n"
            "r6 = r3 * r6 (f) #\n"
            "r7 = [r2+20]\n"
            "r3 = fmax(r3, r6)\n"
            "r15 = r3 & 0x7FFFFFFF\n"
            "r15 = r7 + r15 (f) #\n"
            "r4 = [r2+24]\n"
            "r3 = r3 / r15 (f)\n"
            "r4 = r3 + r4 (f) #\n"
            "r3 = [r2+0]\n"
            "r4 = r4 * r9 (f)\n"
            "[r0++=4] = r4\n"
            "if (--r14 != 0) goto .Lnoise%=\n"
            "goto .Ldone%=\n"
            ".Ldraw0%=:\n"
            "r8 = r8 - r4 (f) #\n"
            "r6 = [r2+36]\n"
            "r3 = [r2+28]\n"
            "r4 = [r2+32]\n"
            "r7 = [r2+40]\n"
            "r3 = r3 * r6\n"
            "r4 = r4 * r6\n"
            "r3 = r3 + r7\n"
            "r4 = r4 + r7\n"
            "[r2+28] = r3\n"
            "[r2+32] = r4\n"
            "r3 = utof(r3) #\n"
            "r6 = [r2+44]\n"
            "r4 = utof(r4) #\n"
            "r7 = [r2+48]\n"
            "r3 = r3 * r6 (f)\n"
            "r4 = r4 * r6 (f)\n"
            "r3 = r3 - r7 (f)\n"
            "r4 = r4 - r7 (f) #\n"
            "[r2+8] = r3\n"
            "[r2+12] = r4\n"
            "if (r2 != 0) goto .Ldrawn0%=\n"
            ".Ldraw1%=:\n"
            "r8 = r8 - r4 (f) #\n"
            "r6 = [r2+36]\n"
            "r3 = [r2+28]\n"
            "r4 = [r2+32]\n"
            "r7 = [r2+40]\n"
            "r3 = r3 * r6\n"
            "r4 = r4 * r6\n"
            "r3 = r3 + r7\n"
            "r4 = r4 + r7\n"
            "[r2+28] = r3\n"
            "[r2+32] = r4\n"
            "r3 = utof(r3) #\n"
            "r6 = [r2+44]\n"
            "r4 = utof(r4) #\n"
            "r7 = [r2+48]\n"
            "r3 = r3 * r6 (f)\n"
            "r4 = r4 * r6 (f)\n"
            "r3 = r3 - r7 (f)\n"
            "r4 = r4 - r7 (f) #\n"
            "[r2+8] = r3\n"
            "[r2+12] = r4\n"
            "if (r2 != 0) goto .Ldrawn1%=\n"
            ".Ldraw2%=:\n"
            "r8 = r8 - r4 (f) #\n"
            "r6 = [r2+36]\n"
            "r3 = [r2+28]\n"
            "r4 = [r2+32]\n"
            "r7 = [r2+40]\n"
            "r3 = r3 * r6\n"
            "r4 = r4 * r6\n"
            "r3 = r3 + r7\n"
            "r4 = r4 + r7\n"
            "[r2+28] = r3\n"
            "[r2+32] = r4\n"
            "r3 = utof(r3) #\n"
            "r6 = [r2+44]\n"
            "r4 = utof(r4) #\n"
            "r7 = [r2+48]\n"
            "r3 = r3 * r6 (f)\n"
            "r4 = r4 * r6 (f)\n"
            "r3 = r3 - r7 (f)\n"
            "r4 = r4 - r7 (f) #\n"
            "[r2+8] = r3\n"
            "[r2+12] = r4\n"
            "if (r2 != 0) goto .Ldrawn2%=\n"
            ".Ldraw3%=:\n"
            "r8 = r8 - r4 (f) #\n"
            "r6 = [r2+36]\n"
            "r3 = [r2+28]\n"
            "r4 = [r2+32]\n"
            "r7 = [r2+40]\n"
            "r3 = r3 * r6\n"
            "r4 = r4 * r6\n"
            "r3 = r3 + r7\n"
            "r4 = r4 + r7\n"
            "[r2+28] = r3\n"
            "[r2+32] = r4\n"
            "r3 = utof(r3) #\n"
            "r6 = [r2+44]\n"
            "r4 = utof(r4) #\n"
            "r7 = [r2+48]\n"
            "r3 = r3 * r6 (f)\n"
            "r4 = r4 * r6 (f)\n"
            "r3 = r3 - r7 (f)\n"
            "r4 = r4 - r7 (f) #\n"
            "[r2+8] = r3\n"
            "[r2+12] = r4\n"
            "if (r2 != 0) goto .Ldrawn3%=\n"
            ".Ldone%=:\n"
            : "+r"(a), "+r"(b), "+r"(phase), "+r"(gain_a), "+r"(gain_b),
              "+r"(n)
            : "r"(constants), "r"(mix), "r"(loss_a), "r"(loss_b)
            : "r3", "r4", "r5", "r6", "r7", "r15", "memory", "cc");
        out = a;
        aux = b;
        rng = data.rng_b;
        clock = phase;
        envelope_a = gain_a;
        envelope_b = gain_b;
      } else {
        // With unequal clocks both hats keep their own.
        shared.rng = rng;
        if (together) noise_clock_ = other.noise_clock_ = clock;
        envelope_ = envelope_a;
        other.envelope_ = envelope_b;
        noise_sample_ = data.noise_a;
        other.noise_sample_ = data.noise_b;
        RenderLocalNoise(coefficients, shared, out, block);
        other.RenderLocalNoise(coefficients, shared, aux, block);
        out += block;
        aux += block;
        rng = shared.rng;
        clock = noise_clock_;
        envelope_a = envelope_;
        envelope_b = other.envelope_;
        data.noise_a = noise_sample_;
        data.noise_b = other.noise_sample_;
      }
    }
    shared.rng = rng;
    if (together) noise_clock_ = other.noise_clock_ = clock;
    envelope_ = envelope_a;
    other.envelope_ = envelope_b;
    noise_sample_ = data.noise_a;
    other.noise_sample_ = data.noise_b;
  }
#endif

#if FM1_PLAITS_HIHAT_LOCAL_STATE
  __attribute__((noinline)) void RenderLocalNoise(
      const HiHatControlCoefficients& coefficients,
      HatNoise& noise,
      float* out,
      size_t size) {
    const float noise_f = noise.step;
    const float noisiness = noise.mix;
    // Keep the clock, generator and VCA in one pass. The VCA takes
    // no random draws, so the two hats retain the same shared sequence.
    uint32_t rng = noise.rng;
    float noise_clock = noise_clock_;
    float noise_sample = noise_sample_;
    float envelope = envelope_;
    const float envelope_decay = coefficients.envelope_decay;
    const float cut_decay = coefficients.cut_decay;
    for (size_t i = 0; i < size; ++i) {
      noise_clock += noise_f;
      if (noise_clock >= 1.0f) {
        noise_clock -= 1.0f;
        noise_sample = KitRandomFloat<true>(&rng) - 0.5f;
      }
      const float sample = out[i] + noisiness * (noise_sample - out[i]);
      VCA vca;
      envelope *= envelope > 0.5f || !two_stage_envelope
          ? envelope_decay
          : cut_decay;
      out[i] = vca(sample, envelope);
    }
    noise.rng = rng;
    noise_clock_ = noise_clock;
    noise_sample_ = noise_sample;
    envelope_ = envelope;
  }
#endif

  __attribute__((always_inline)) inline void RenderNoise(
      bool sustain,
      float accent,
      float decay,
      const HiHatControlCoefficients& coefficients,
      HatNoise& noise,
      float* out,
      size_t size) {
    // This is not at all part of the 808 circuit! But to add more variety, we
    // add a variable amount of clocked noise to the output of the 6 schmitt
    // trigger oscillators.
#if FM1_PLAITS_HIHAT_LOCAL_STATE
    RenderLocalNoise(coefficients, noise, out, size);
#else
    const float noise_f = noise.step;
    const float noisiness = noise.mix;
    for (size_t i = 0; i < size; ++i) {
      noise_clock_ += noise_f;
      if (noise_clock_ >= 1.0f) {
        noise_clock_ -= 1.0f;
        noise_sample_ = KitRandomFloat<true>(&noise.rng) - 0.5f;
      }
      out[i] += noisiness * (noise_sample_ - out[i]);
    }

    // Apply VCA.
    stmlib::ParameterInterpolator sustain_gain(
        &sustain_gain_,
        accent * decay,
        size);
    for (size_t i = 0; i < size; ++i) {
      VCA vca;
      envelope_ *= envelope_ > 0.5f || !two_stage_envelope
          ? coefficients.envelope_decay
          : coefficients.cut_decay;
      out[i] = vca(out[i], sustain ? sustain_gain.Next() : envelope_);
    }
#endif
  }

  void RenderHighPass(float* out, size_t size) {
#if FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS && \
    defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    HatFilter<stmlib::FILTER_MODE_HIGH_PASS>(hpf_, out, nullptr, size);
#elif FM1_PLAITS_HIHAT_LOCAL_SVF_COEFFICIENTS
    HatFilter<stmlib::FILTER_MODE_HIGH_PASS>(hpf_, out, size);
#else
    hpf_.Process<stmlib::FILTER_MODE_HIGH_PASS>(out, out, size);
#endif
  }

  // What a hat carries from one render to the next. The filter coefficients
  // are recomputed by the next render, and the sustain gain is never used.
  struct SavedState {
    float envelope;
    float noise_clock;
    float noise_sample;
    typename MetallicNoiseSource::SavedState metallic_noise;
    stmlib::Svf::History noise_coloration_svf;
    stmlib::Svf::History hpf;
  };

  void SaveState(SavedState* dest) const {
    dest->envelope = envelope_;
    dest->noise_clock = noise_clock_;
    dest->noise_sample = noise_sample_;
    metallic_noise_.SaveState(&dest->metallic_noise);
    dest->noise_coloration_svf = noise_coloration_svf_.history();
    dest->hpf = hpf_.history();
  }

  // Call after Init.
  void RestoreState(const SavedState& src) {
    envelope_ = src.envelope;
    noise_clock_ = src.noise_clock;
    noise_sample_ = src.noise_sample;
    metallic_noise_.RestoreState(src.metallic_noise);
    noise_coloration_svf_.set_history(src.noise_coloration_svf);
    hpf_.set_history(src.hpf);
  }

 private:
  float envelope_;
  float noise_clock_;
  float noise_sample_;
  float sustain_gain_;

  MetallicNoiseSource metallic_noise_;
  stmlib::Svf noise_coloration_svf_;
  stmlib::Svf hpf_;
  
  DISALLOW_COPY_AND_ASSIGN(HiHat);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_HI_HAT_H_
