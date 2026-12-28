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
// Additive synthesis with 32 partials.


#include "plaits/dsp/engine/additive_engine.h"

#include <algorithm>

#include "plaits/dsp/oscillator/sine_oscillator.h"

namespace plaits {

using namespace std;
using namespace stmlib;

namespace {
inline uint32_t FloatBits(float value) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof(bits));
  return bits;
}

// The amplitudes, their targets, then the three controls of the targets.
const int kKeyOffset = 2 * kNumHarmonics;

__attribute__((noinline))
void ComputeTargets(float centroid, float slope, float bumps,
                     float* targets, size_t count, float margin) {
#pragma clang fp reassociate(off)
  const float n = static_cast<float>(count) - 1.0f;
  const float center = centroid * (n + margin) - 0.5f * margin;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Both callers request a whole number of groups of four (24 or 8).
  __builtin_assume((count & 3) == 0);
#pragma clang loop unroll_count(2)
#endif
  for (size_t i = 0; i < count; ++i) {
    float order = __builtin_fabsf(static_cast<float>(i) - center) * slope;
    // Inside the bump the original gain + abs(gain) is 2 * (1 - order).
    // This power-of-two scaling is exact. R3 doubles the slope once.
    float gain = 2.0f - 2.0f * order;
    if (__builtin_expect(gain <= 0.0f, 0)) {
      *targets++ = 0.0f;
      continue;
    }
    gain *= gain;
    float b = 0.25f + order * bumps;
    float bump_factor = 1.0f + Sine(b);
    gain *= bump_factor;
    gain *= gain;
    gain *= gain;
    *targets++ = gain;
  }
}
}  // namespace

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// The voice's run buffer, this engine, its amplitudes and the sine table
// share the 8 KiB arena of a chord voice.
static_assert(sizeof(float) * (2 * kMaxRunSize + kKeyOffset + 3 +
                               HarmonicOscillator::kTableSize) +
                  sizeof(AdditiveEngine) + 16 <= 8192,
              "the sine table does not fit a compact arena");
#endif

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Init(BufferAllocator* allocator) {
  amplitudes_ = allocator->Allocate<float>(kKeyOffset + 3);
  // Force the first render to initialize every oscillator target.
  last_note_ = __builtin_nanf("");
  amplitudes_[kKeyOffset] = __builtin_nanf("");
  fixed_ = false;
  held_ = false;
  moving_main_ = 0;
  moving_ = 0;
  steady = false;
  harmonic_oscillator_.Init();
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  harmonic_oscillator_.InitTable(
      allocator->Allocate<float>(HarmonicOscillator::kTableSize));
#endif
}

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Reset() {
  fill(&amplitudes_[0], &amplitudes_[kNumHarmonics], 0.0f);
  last_note_ = __builtin_nanf("");
  amplitudes_[kKeyOffset] = __builtin_nanf("");
  fixed_ = false;
  held_ = false;
  moving_main_ = 0;
  moving_ = 0;
  steady = false;
}

// Smooth before normalizing, as in the original. Even a small error in
// the normalization feeds back into the next block, changing when a held
// spectrum settles. Keep the targets cached, including the sine lookup.
inline __attribute__((always_inline)) void AdditiveEngine::Smooth(
    const float* amplitudes, const float* targets, float* next,
    float* main_sum, float* organ_sum) {
#pragma clang fp reassociate(off)
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
  const float k = 0.00137786439f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100 || PLAITS_ORIGINAL_CLOCK
  /* Reference rate: the official Mutable Instruments constant. */
  const float k = 0.001f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
  const float k = 0.00091878734f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
  const float k = 0.00114835224f;
#else
#error "Additive amplitude smoothing has no rate calibration for this source rate"
#endif
  float main = 0.001f;
  float organ = 0.001f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  register const float* from __asm__("r0") = amplitudes;
  register const float* to __asm__("r1") = targets;
  register float* dest __asm__("r2") = next;
  register float sum __asm__("r8");
  register float rate __asm__("r9") = k;
  // Both sums start from the same bias.
  register float bias __asm__("r3") = organ;
  register float sum_main __asm__("r12");
  // Two groups of sixteen. The last eight belong to the organ. Each # pairs
  // an operation with a memory access. The reads past the end stay inside
  // the same allocation.
#define FM1_SMOOTH_PAIR \
      "r14 = r5 - r4 (f) #\n" "r6 = [r0++=4]\n" \
      "r14 = r14 * r9 (f) #\n" "r5 = [r1++=4]\n" \
      "r15 = r7 - r6 (f) #\n" "r7 = [r1++=4]\n" \
      "r4 = r4 + r14 (f)\n" \
      "r15 = r15 * r9 (f) #\n" "[r2++=4] = r4\n" \
      "r8 = r8 + r4 (f) #\n" "r4 = [r0++=4]\n" \
      "r6 = r6 + r15 (f)\n" \
      "r8 = r8 + r6 (f) #\n" "[r2++=4] = r6\n"
  __asm__ volatile(
      "r10 = 2 #\n" "r4 = [r0++=4]\n"
      "r8 = r3 #\n" "r5 = [r1++=4]\n"
      "r7 = [r1++=4]\n"
      ".Lsmooth%=:\n"
      FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR
      "if (r10 == 1) {\n"
      "r12 = r8\n"
      "r8 = r3\n"
      "}\n"
      FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR FM1_SMOOTH_PAIR
      "if (--r10 != 0) goto .Lsmooth%=\n"
      : "+r"(from), "+r"(to), "+r"(dest), "=&r"(sum),
        "=&r"(sum_main)
      : "r"(rate), "r"(bias)
      : "r4", "r5", "r6", "r7", "r10", "r14", "r15", "memory", "cc");
#undef FM1_SMOOTH_PAIR
  main = sum_main;
  organ = sum;
#else
  for (int i = 0; i < kNumHarmonics; ++i) {
    const float a = amplitudes[i];
    next[i] = a + k * (targets[i] - a);
    (i < kNumMainHarmonics ? main : organ) += next[i];
  }
#endif
  *main_sum = main;
  *organ_sum = organ;
}

__attribute__((noinline)) void AdditiveEngine::Release() {
  held_ = false;
  steady = false;
  // Hold replaced the gains.
  harmonic_oscillator_.SetGains();
}

// Render has found a harmonic at rest. Start with the one that was found
// moving last. The order of these comparisons does not affect the result.
__attribute__((noinline)) bool AdditiveEngine::Settled(
    const float* amplitudes, const float* next, float main_scale,
    float organ_scale) {
  int i = moving_;
  // Render usually has just checked this one.
  if (i < kNumMainHarmonics) ++i;
  int left = kNumHarmonics;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
  do {
    const float scale = i < kNumMainHarmonics ? main_scale : organ_scale;
    if (FloatBits(amplitudes[i]) != FloatBits(next[i] * scale)) {
      moving_ = static_cast<uint8_t>(i);
      if (i < kNumMainHarmonics) moving_main_ = static_cast<uint8_t>(i);
      return false;
    }
    i = (i + 1) & (kNumHarmonics - 1);
  } while (--left);
  return true;
}

void AdditiveEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  if (!size) return;
  const float centroid = parameters.timbre;
  const float morph = parameters.morph;
  const float raw_bumps = parameters.harmonics;
  float* const amplitudes = amplitudes_;
  float* const targets = &amplitudes[kNumHarmonics];
  float* const key = &amplitudes[kKeyOffset];
  // The same note keeps its frequency and the gains that depend on it.
  bool held = true;
  if (__builtin_expect(FloatBits(last_note_) != FloatBits(parameters.note), 0)) {
    last_note_ = parameters.note;
    harmonic_oscillator_.SetFrequency(NoteToFrequency(parameters.note));
    held = false;
    // The new gains replace the held amplitudes.
    held_ = false;
    steady = false;
  }
  if (__builtin_expect(FloatBits(key[0]) != FloatBits(centroid), 0) ||
      __builtin_expect(FloatBits(key[1]) != FloatBits(morph), 0) ||
      __builtin_expect(FloatBits(key[2]) != FloatBits(raw_bumps), 0)) {
    key[0] = centroid;
    key[1] = morph;
    key[2] = raw_bumps;
    fixed_ = false;
    if (held_) Release();
    const float raw_slope = (1.0f - 0.6f * raw_bumps) * morph;
    const float slope = 0.01f + 1.99f * raw_slope * raw_slope * raw_slope;
    const float bumps = 16.0f * raw_bumps * raw_bumps;
    const float margin = (1.0f / slope - 1.0f) / (1.0f + bumps);
    ComputeTargets(
        centroid, slope, bumps, targets, kNumMainHarmonics, margin);
    ComputeTargets(
        centroid, slope, bumps, targets + kNumMainHarmonics,
        kNumOrganHarmonics, margin);
  }

  float next[kNumHarmonics];
  const float* spectrum = amplitudes;
  float main_scale = 1.0f;
  float organ_scale = 1.0f;
  bool fixed = fixed_;
#if PLAITS_USE_RENDER_CHUNK24
  // The official engine smooths the amplitudes once per 12-frame render.
  // A 24-frame render therefore takes two full smoothing steps with this
  // call's controls.
  if (size == kMaxBlockSize && !fixed) {
    float main_sum, organ_sum;
    Smooth(amplitudes, targets, next, &main_sum, &organ_sum);
    main_scale = 1.0f / main_sum;
    organ_scale = 1.0f / organ_sum;
    if (Settled(amplitudes, next, main_scale, organ_scale)) {
      fixed_ = fixed = true;
      spectrum = next;
    } else {
      held = false;
      for (int j = 0; j < kNumHarmonics; ++j) {
        amplitudes[j] =
            next[j] * (j < kNumMainHarmonics ? main_scale : organ_scale);
      }
    }
  }
#endif
  if (__builtin_expect(!fixed, 1)) {
    float main_sum, organ_sum;
    Smooth(amplitudes, targets, next, &main_sum, &organ_sum);
    spectrum = next;
    // The harmonic that moved in the previous block usually moves again.
    int j = moving_main_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Load the index before the divisions, to have it ready after them.
    __asm__("" : "+r"(j), "+r"(main_sum), "+r"(organ_sum));
#endif
    main_scale = 1.0f / main_sum;
    organ_scale = 1.0f / organ_sum;
    if (__builtin_expect(FloatBits(amplitudes[j]) ==
                         FloatBits(next[j] * main_scale), 0)) {
      fixed_ = fixed = Settled(amplitudes, next, main_scale, organ_scale);
    }
  }

  if (__builtin_expect(fixed, 0)) {
    // A short call can still move a ramp that a full block would leave
    // unchanged. Longer runs are safe once a 12-frame step rounds away.
    held = held && size >= kBlockSize &&
        (held_ || harmonic_oscillator_.Hold(amplitudes));
    if (!held && held_) Release();
  } else {
    // Release has run if the spectrum was held.
    held = false;
  }
  if (__builtin_expect(held, 0)) {
    // Nothing moves, so every longer call would render the same frames.
    held_ = true;
    steady = true;
    harmonic_oscillator_.RenderHeld(out, aux, size, parameters.skip);
    return;
  }
  harmonic_oscillator_.Render(
      spectrum, main_scale, organ_scale, amplitudes, out, aux, size,
      parameters.skip);
}

}  // namespace plaits
