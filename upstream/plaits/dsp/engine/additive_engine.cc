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

inline float FastAmplitudeSine(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The phase is nonnegative, so floor and truncation agree. Keep
  // the integer part in float to avoid a conversion in each direction.
  float integral;
  __asm__("%0 = ftof(%1) (floor)" : "=r"(integral) : "r"(phase));
  const float wrapped = phase - integral;
#else
  const int32_t integral = static_cast<int32_t>(phase);
  const float wrapped = phase - static_cast<float>(integral);
#endif
  // Phase starts at 0.25, so every fractional phase is a multiple of
  // 2^-25. Distances up to a half cycle are exact on that grid.
  // Fold once and use the sign of the distance for the final polarity.
  const float signed_distance = 0.5f - wrapped;
  const float distance = __builtin_fabsf(signed_distance);
  const float x = 0.5f - distance;
  const float y = 16.0f * x * distance;
  const float corrected = y + 0.225f * (y * y - y);
  return __builtin_copysignf(corrected, signed_distance);
}

namespace {
inline uint32_t FloatBits(float value) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof(bits));
  return bits;
}

// The amplitudes, their targets, then the three controls of the targets.
const int kKeyOffset = 2 * kNumHarmonics;

__attribute__((noinline))
float ComputeTargets(float centroid, float slope, float bumps,
                     float* targets, size_t count, float shared_margin) {
#pragma clang fp reassociate(off)
  const float n = static_cast<float>(count) - 1.0f;
  const float margin = shared_margin;
  const float center = centroid * (n + margin) - 0.5f * margin;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Both callers request a whole number of groups of four (24 or 8).
  __builtin_assume((count & 3) == 0);
#endif
  float total = 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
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
    float bump_factor = 1.0f + FastAmplitudeSine(b);
    gain *= bump_factor;
    gain *= gain;
    gain *= gain;
    *targets++ = gain;
    total += gain;
  }
  return total;
}
}  // namespace

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Init(BufferAllocator* allocator) {
  amplitudes_ = allocator->Allocate<float>(kKeyOffset + 3);
  // Force the first render to initialize every oscillator target.
  last_frequency_ = -1.0f;
  targets_valid_ = false;
  fixed_ = 0;
  harmonic_oscillator_.Init();
}

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Reset() {
  fill(&amplitudes_[0], &amplitudes_[kNumHarmonics], 0.0f);
  main_.amplitude = organ_.amplitude = 0.0f;
  last_frequency_ = -1.0f;
  targets_valid_ = false;
  fixed_ = 0;
}

// The official engine smooths each amplitude (ONE_POLE) once per 12 frames,
// then divides the bank by its sum. In exact arithmetic one or two of these
// steps are a single blend of the amplitude and its target, and the sums in
// between follow from those of the amplitudes and targets.
//
// About the original order of smoothing and normalization: "this is not a
// proper LP filter because of the normalization. But in spite of its strange
// working, this line turns out to be absolutely essential. I have tried both
// normalizing the LP-ed spectrum, and LP-ing the normalized spectrum, and
// both of them cause more annoyances than this "incorrect" solution."
__attribute__((noinline)) bool AdditiveEngine::UpdateAmplitudes(
    float* amplitudes, const float* targets, int count, Totals* totals,
    bool twice) {
#pragma clang fp reassociate(off)
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
  const float k = 0.00137786439f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100
  /* Reference rate: the official Mutable Instruments constant. */
  const float k = 0.001f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
  const float k = 0.00091878734f;
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
  const float k = 0.00114835224f;
#else
#error "Additive amplitude smoothing has no rate calibration for this source rate"
#endif
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The banks have 24 and 8 amplitudes.
  __builtin_assume(count > 0 && (count & 3) == 0);
#endif
  const float bias = 0.001f + k * totals->target;
  float scale = 1.0f / (bias + (1.0f - k) * totals->amplitude);
  float keep = (1.0f - k) * scale;
  float blend = k * scale;
  if (twice) {
    // The first normalized sum is 1 - 0.001 * scale.
    scale = 1.0f / (bias + (1.0f - k) * (1.0f - 0.001f * scale));
    blend = (blend * (1.0f - k) + k) * scale;
    keep *= (1.0f - k) * scale;
  }
  // Add the difference last, for the resolution of the original filter.
  const float leak = 1.0f - keep;
  uint32_t changed = 0;
  float total = 0.0f;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
  for (int i = 0; i < count; ++i) {
    const float a = amplitudes[i];
    const float next = a + (blend * targets[i] - leak * a);
    changed |= FloatBits(a) ^ FloatBits(next);
    amplitudes[i] = next;
    total += next;
  }
  totals->amplitude = total;
  return changed != 0;
}

void AdditiveEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = NoteToFrequency(parameters.note);

  const float centroid = parameters.timbre;
  const float raw_bumps = parameters.harmonics;
  const float raw_slope = (1.0f - 0.6f * raw_bumps) * parameters.morph;
  const float slope = 0.01f + 1.99f * raw_slope * raw_slope * raw_slope;
  const float bumps = 16.0f * raw_bumps * raw_bumps;
  float* const amplitudes = amplitudes_;
  float* const targets = &amplitudes[kNumHarmonics];
  float* const key = &amplitudes[kKeyOffset];
  if (!targets_valid_ ||
      FloatBits(key[0]) != FloatBits(centroid) ||
      FloatBits(key[1]) != FloatBits(slope) ||
      FloatBits(key[2]) != FloatBits(bumps)) {
    key[0] = centroid;
    key[1] = slope;
    key[2] = bumps;
    targets_valid_ = true;
    fixed_ = 0;
    const float margin = (1.0f / slope - 1.0f) / (1.0f + bumps);
    main_.target = ComputeTargets(
        centroid, slope, bumps, targets, kNumMainHarmonics, margin);
    organ_.target = ComputeTargets(
        centroid, slope, bumps, targets + kNumMainHarmonics,
        kNumOrganHarmonics, margin);
  }

  // The official engine smooths the amplitudes once per 12-frame render.
  // A 24-frame render (PLAITS_USE_RENDER_CHUNK24) therefore takes two full
  // smoothing steps with this call's controls.
#if PLAITS_USE_RENDER_CHUNK24
  const bool twice = size == kMaxBlockSize;
#else
  const bool twice = false;
#endif
  const uint8_t steps = twice ? 2 : 1;
  bool same_targets = FloatBits(last_frequency_) == FloatBits(f0);
  if (!(fixed_ & steps)) {
    const bool main_changed = UpdateAmplitudes(
        amplitudes, targets, kNumMainHarmonics, &main_, twice);
    const bool organ_changed = UpdateAmplitudes(
        amplitudes + kNumMainHarmonics, targets + kNumMainHarmonics,
        kNumOrganHarmonics, &organ_, twice);
    if (main_changed || organ_changed) {
      fixed_ = 0;
      same_targets = false;
    } else {
      fixed_ |= steps;
    }
  }
  last_frequency_ = f0;

  harmonic_oscillator_.Render(
      f0, amplitudes, out, aux, size, parameters.skip, same_targets);
}

}  // namespace plaits
