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
#include <stdio.h>

#ifndef FM1_HARMONIC_CACHE_TEST
#define FM1_HARMONIC_CACHE_TEST 0
#endif

#include "stmlib/dsp/cosine_oscillator.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"


#ifndef FM1_HARMONIC_CLENSHAW
#define FM1_HARMONIC_CLENSHAW 1
#endif

#if FM1_HARMONIC_TRIPLE_RAM
#define FM1_HARMONIC_RENDER_TRIPLE(oscillator, high, companion, ...) \
  RenderTripleRamBridge<12, 1>(oscillator, high, companion, __VA_ARGS__)
#else
#define FM1_HARMONIC_RENDER_TRIPLE(oscillator, high, companion, ...) \
  oscillator.RenderTriple<1, kOrganMask>(high, companion, __VA_ARGS__)
#endif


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
const size_t kCachedTargetCount = 32;
const size_t kCacheMetadataOffset = kNumHarmonics + kCachedTargetCount;
const size_t kCacheAllocationCount = kCacheMetadataOffset + 4;
#if FM1_HARMONIC_CACHE_TEST
uint32_t harmonic_target_cache_hits = 0;
uint32_t harmonic_target_cache_misses = 0;
uint32_t harmonic_target_cache_unavailable = 0;
uint32_t harmonic_target_cache_state_mismatches = 0;
uint32_t harmonic_target_cache_first_index = 0xffffffffu;
uint32_t harmonic_target_cache_first_actual = 0;
uint32_t harmonic_target_cache_first_reference = 0;
uint32_t harmonic_target_cache_test_serial = 0;
uint32_t harmonic_target_cache_first_serial = 0xffffffffu;
uint32_t harmonic_target_cache_first_hit = 0;
uint32_t harmonic_target_cache_first_key[3] = {0, 0, 0};
uint32_t harmonic_target_cache_raw_target_mismatches = 0;
uint32_t harmonic_target_cache_first_raw_index = 0xffffffffu;
uint32_t harmonic_target_cache_first_raw_actual = 0;
uint32_t harmonic_target_cache_first_raw_reference = 0;
float harmonic_target_cache_reference_targets[kNumHarmonics];
bool harmonic_target_cache_test_hit = false;
uint32_t harmonic_target_cache_test_key[3] = {0, 0, 0};
#endif
inline uint32_t HarmonicFloatBits(float value) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof(bits));
  return bits;
}
__attribute__((noinline))
void ComputeCachedTargets(float centroid, float slope, float bumps,
                          float* targets, size_t count,
                          float shared_margin) {
  const float n = static_cast<float>(count) - 1.0f;
  const float margin = shared_margin;
  const float center = centroid * (n + margin) - 0.5f * margin;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Both callers request a whole number of groups of four (24 or 8).
  __builtin_assume((count & 3) == 0);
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
  }
}
void ApplyCachedTargets(float* amplitudes, const int* indices, size_t count,
                        const float* targets, int steps = 1) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    PLAITS_INTERNAL_SAMPLE_RATE == 44100
  // Only integer_harmonics has 24 entries, already in contiguous order.
  // Keep the R3 sum in that order and the original per-partial division.
  if (count == 24) {
#pragma clang fp reassociate(off)
    float sum = 0.001f;
#pragma clang loop unroll_count(8)
    for (int i = 0; i < 24; ++i) {
      float a = amplitudes[i];
      const float d = targets[i] - a;
      a += d * 0.001f;
      amplitudes[i] = a;
      sum += a;
    }
    // A 24-frame render smooths twice. Each second step only needs
    // its own normalized amplitude and the completed first sum. Keep
    // that division, then smooth before writing the amplitude back.
    if (steps == 2) {
      const float previous_sum = sum;
      sum = 0.001f;
#pragma clang loop unroll_count(8)
      for (int i = 0; i < 24; ++i) {
        float a = amplitudes[i] / previous_sum;
        a += (targets[i] - a) * 0.001f;
        amplitudes[i] = a;
        sum += a;
      }
    }
#pragma clang loop unroll_count(8)
    for (int i = 0; i < 24; ++i) amplitudes[i] /= sum;
    return;
  }
#endif
  float sum = 0.001f;
  for (size_t i = 0; i < count; ++i) {
    const int j = indices[i];
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
    ONE_POLE(amplitudes[j], targets[i], 0.00137786439f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100
    /* Reference rate: the official Mutable Instruments constant. */
    ONE_POLE(amplitudes[j], targets[i], 0.001f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
    ONE_POLE(amplitudes[j], targets[i], 0.00091878734f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
    ONE_POLE(amplitudes[j], targets[i], 0.00114835224f);
#else
#error "Additive amplitude smoothing has no rate calibration for this source rate"
#endif
    sum += amplitudes[j];
  }
  sum = 1.0f / sum;
  for (size_t i = 0; i < count; ++i) amplitudes[indices[i]] *= sum;
}
}  // namespace

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Init(BufferAllocator* allocator) {
  amplitudes_ = allocator->Allocate<float>(kCacheAllocationCount);
  amplitudes_[kCacheMetadataOffset + 3] = 0.0f;
  last_target_frequency_ = 0.0f;
  for (int i = 0; i < kNumHarmonicOscillators; ++i) {
    harmonic_oscillator_[i].Init();
  }
}

PLAITS_COLD_INIT_ATTR void AdditiveEngine::Reset() {
  fill(
      &amplitudes_[0],
      &amplitudes_[kNumHarmonics],
      0.0f);
  amplitudes_[kCacheMetadataOffset + 3] = 0.0f;
  last_target_frequency_ = 0.0f;
}

void AdditiveEngine::UpdateAmplitudes(
    float centroid,
    float slope,
    float bumps,
    float* amplitudes,
    const int* harmonic_indices,
    size_t num_harmonics,
    float shared_margin) {
  const float n = (static_cast<float>(num_harmonics) - 1.0f);
  const float margin = shared_margin;
  const float center = centroid * (n + margin) - 0.5f * margin;

  float sum = 0.001f;

  for (size_t i = 0; i < num_harmonics; ++i) {
    float order = __builtin_fabsf(static_cast<float>(i) - center) * slope;
    float gain = 1.0f - order;
    gain += __builtin_fabsf(gain);
    gain *= gain;

    float b = 0.25f + order * bumps;
    float bump_factor = 1.0f + FastAmplitudeSine(b);

    gain *= bump_factor;
    gain *= gain;
    gain *= gain;
    
    int j = harmonic_indices[i];
#if 1 && FM1_HARMONIC_CACHE_TEST
    harmonic_target_cache_reference_targets[j] = gain;
#endif
    
    // Warning about the following line: this is not a proper LP filter because
    // of the normalization. But in spite of its strange working, this line
    // turns out to be absolutely essential.
    //
    // I have tried both normalizing the LP-ed spectrum, and LP-ing the
    // normalized spectrum, and both of them cause more annoyances than this
    // "incorrect" solution.
    
    /* Match the reference 44.1 kHz smoothing interval for this block update. */
#if PLAITS_INTERNAL_SAMPLE_RATE == 32000
    ONE_POLE(amplitudes[j], gain, 0.00137786439f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 44100
    /* Reference rate: the official Mutable Instruments constant. */
    ONE_POLE(amplitudes[j], gain, 0.001f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 48000
    ONE_POLE(amplitudes[j], gain, 0.00091878734f);
#elif PLAITS_INTERNAL_SAMPLE_RATE == 38400
    ONE_POLE(amplitudes[j], gain, 0.00114835224f);
#else
#error "Additive amplitude smoothing has no rate calibration for this source rate"
#endif
    sum += amplitudes[j];
  }

  sum = 1.0f / sum;

  for (size_t i = 0; i < num_harmonics; ++i) {
    amplitudes[harmonic_indices[i]] *= sum;
  }
}

inline float Bump(float x, float centroid, float slope) {
  float d = __builtin_fabsf(x - centroid);
  float bump = 1.0f - d * slope;
  return bump + __builtin_fabsf(bump);
}

const int integer_harmonics[24] = {
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
  16, 17, 18, 19, 20, 21, 22, 23
};

constexpr int organ_harmonics[8] = {
  0, 1, 2, 3, 5, 7, 9, 11
};

// Reset clears all twelve organ amplitudes. Only the eight indices
// above ever acquire targets, so the others remain zero for every ramp.
constexpr uint32_t OrganMask(size_t count) {
  return count ? (1u << organ_harmonics[count - 1]) | OrganMask(count - 1) : 0u;
}
constexpr uint32_t kOrganMask =
    OrganMask(sizeof(organ_harmonics) / sizeof(organ_harmonics[0]));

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
  const float shared_margin = (1.0f / slope - 1.0f) / (1.0f + bumps);
#if FM1_HARMONIC_CACHE_TEST
  float amplitude_reference[kNumHarmonics];
  __builtin_memcpy(amplitude_reference, amplitudes_, sizeof(amplitude_reference));
#endif
  float* const raw_targets = &amplitudes_[kNumHarmonics];
  float* const target_cache_metadata = &amplitudes_[kCacheMetadataOffset];
  const uint32_t key_centroid = HarmonicFloatBits(centroid);
  const uint32_t key_slope = HarmonicFloatBits(slope);
  const uint32_t key_bumps = HarmonicFloatBits(bumps);
  // Inspect exponent bits so finite-math-only target flags cannot optimize
  // away the NaN/Inf cache exclusion.
  const bool cache_inputs_valid =
      (key_centroid & 0x7f800000u) != 0x7f800000u &&
      (key_slope & 0x7f800000u) != 0x7f800000u &&
      (key_bumps & 0x7f800000u) != 0x7f800000u;
  bool target_cache_hit = false;
  if (cache_inputs_valid && target_cache_metadata[3] != 0.0f) {
    uint32_t old_key[3];
    __builtin_memcpy(old_key, target_cache_metadata, sizeof(old_key));
    target_cache_hit = old_key[0] == key_centroid &&
        old_key[1] == key_slope && old_key[2] == key_bumps;
  }
  if (!target_cache_hit) {
    ComputeCachedTargets(centroid, slope, bumps, raw_targets, 24,
                         shared_margin);
    ComputeCachedTargets(centroid, slope, bumps, raw_targets + 24, 8,
                         shared_margin);
    if (cache_inputs_valid) {
      const uint32_t key[3] = {key_centroid, key_slope, key_bumps};
      __builtin_memcpy(target_cache_metadata, key, sizeof(key));
      target_cache_metadata[3] = 1.0f;
    } else {
      target_cache_metadata[3] = 0.0f;
    }
#if FM1_HARMONIC_CACHE_TEST
    ++harmonic_target_cache_misses;
#endif
  } else {
#if FM1_HARMONIC_CACHE_TEST
    ++harmonic_target_cache_hits;
#endif
  }
#if FM1_HARMONIC_CACHE_TEST
  harmonic_target_cache_test_hit = target_cache_hit;
  harmonic_target_cache_test_key[0] = key_centroid;
  harmonic_target_cache_test_key[1] = key_slope;
  harmonic_target_cache_test_key[2] = key_bumps;
#endif
#if FM1_HARMONIC_CACHE_TEST
#define FM1_HARMONIC_UPDATE_AMPLITUDES(c, s, b, a, indices, count, margin, offset) \
  do { \
    ++harmonic_target_cache_test_serial; \
    ApplyCachedTargets((a), (indices), (count), target_cache + (offset)); \
    UpdateAmplitudes((c), (s), (b), amplitude_reference + (offset), \
                     (indices), (count), (margin)); \
    for (size_t test_i = 0; test_i < (count); ++test_i) { \
      const int test_j = (indices)[test_i]; \
      const uint32_t target_actual_bits = HarmonicFloatBits(target_cache[(offset) + test_i]); \
      const uint32_t target_reference_bits = \
          HarmonicFloatBits(harmonic_target_cache_reference_targets[test_j]); \
      if (target_actual_bits != target_reference_bits) { \
        if (harmonic_target_cache_raw_target_mismatches == 0) { \
          harmonic_target_cache_first_raw_index = (offset) + test_i; \
          harmonic_target_cache_first_raw_actual = target_actual_bits; \
          harmonic_target_cache_first_raw_reference = target_reference_bits; \
        } \
        ++harmonic_target_cache_raw_target_mismatches; \
      } \
      if (HarmonicFloatBits((a)[test_j]) != \
          HarmonicFloatBits(amplitude_reference[(offset) + test_j])) { \
        if (harmonic_target_cache_state_mismatches == 0) { \
          harmonic_target_cache_first_index = (offset) + test_j; \
          harmonic_target_cache_first_actual = HarmonicFloatBits((a)[test_j]); \
          harmonic_target_cache_first_reference = \
              HarmonicFloatBits(amplitude_reference[(offset) + test_j]); \
          harmonic_target_cache_first_serial = harmonic_target_cache_test_serial; \
          harmonic_target_cache_first_hit = harmonic_target_cache_test_hit ? 1u : 0u; \
          for (size_t key_i = 0; key_i < 3; ++key_i) \
            harmonic_target_cache_first_key[key_i] = harmonic_target_cache_test_key[key_i]; \
        } \
        ++harmonic_target_cache_state_mismatches; \
      } \
    } \
  } while (0)
#else
#define FM1_HARMONIC_UPDATE_AMPLITUDES(c, s, b, a, indices, count, margin, offset) \
  ApplyCachedTargets((a), (indices), (count), target_cache + (offset))
#endif
  // The official engine smooths the amplitudes once per 12-frame render.
  // A 24-frame render (PLAITS_USE_RENDER_CHUNK24) therefore takes two full
  // smoothing steps with this call's controls, exactly as two official
  // 12-frame calls would. The step is ONE_POLE followed by normalization,
  // so a single step with a squared coefficient would not be equivalent.
#if PLAITS_USE_RENDER_CHUNK24
  const int amplitude_steps = size == kMaxBlockSize ? 2 : 1;
#else
  const int amplitude_steps = 1;
#endif
  // The last cache word is 0 for invalid, 1 for valid, or 1 + the
  // number of steps proven to leave the entire spectrum unchanged.
  // Compare all amplitudes bitwise before reusing a fixed point.
  // A block with a different step count needs its own comparison.
  const float fixed = static_cast<float>(1 + amplitude_steps);
  const bool fixed_spectrum = target_cache_hit &&
      target_cache_metadata[3] == fixed;
  if (!fixed_spectrum) {
    // Return the spectrum snapshot's stack space before the oscillator runs.
    const auto update = [&](
        float* amplitudes, int steps, bool compare) __attribute__((noinline)) {
      const float* target_cache = amplitudes + kNumHarmonics;
      float previous[kNumHarmonics];
      if (compare) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(6)
#endif
        for (int i = 0; i < kNumHarmonics; ++i) previous[i] = amplitudes[i];
      }
#if !FM1_HARMONIC_CACHE_TEST && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && \
    FM1_TOOLCHAIN_PI32V2_LLVM && PLAITS_INTERNAL_SAMPLE_RATE == 44100
      ApplyCachedTargets(amplitudes, integer_harmonics, 24, target_cache, steps);
#else
      for (int step = 0; step < steps; ++step)
        FM1_HARMONIC_UPDATE_AMPLITUDES(
          centroid, slope, bumps, &amplitudes[0], integer_harmonics, 24,
          shared_margin, 0);
#endif
      for (int step = 0; step < steps; ++step)
        FM1_HARMONIC_UPDATE_AMPLITUDES(
          centroid, slope, bumps, &amplitudes[24], organ_harmonics, 8,
          shared_margin, 24);

      if (compare) {
        int i = 0;
        for (; i < kNumHarmonics; ++i) {
          if (HarmonicFloatBits(previous[i]) !=
              HarmonicFloatBits(amplitudes[i])) break;
        }
        amplitudes[kCacheMetadataOffset + 3] =
            i == kNumHarmonics ? static_cast<float>(1 + steps) : 1.0f;
      }
    };
    update(amplitudes_, amplitude_steps, target_cache_hit);
  }

  // A bitwise fixed spectrum and identical pitch imply identical attenuated
  // targets in all three banks. The oscillators still check their own cache
  // validity, including after any fallback to individual renders.
  const bool same_targets = fixed_spectrum &&
      HarmonicFloatBits(last_target_frequency_) == HarmonicFloatBits(f0);
  last_target_frequency_ = f0;

  // MAIN combines the two integer banks. AUX carries the organ.
  if (FM1_HARMONIC_RENDER_TRIPLE(
          harmonic_oscillator_[0], harmonic_oscillator_[1],
          harmonic_oscillator_[2], f0,
          &amplitudes_[0], out,
          &amplitudes_[12], &amplitudes_[24], aux, size, parameters.skip,
          same_targets)) {
    return;
  }

  // For a nonempty block, the paired path would require the same phase
  // and frequency alignment and distinct outputs as the triple path.
  // Fall back directly to the separate renders.
  harmonic_oscillator_[0].Render<1>(f0, &amplitudes_[0], out, size);
  harmonic_oscillator_[1].Render<13>(f0, &amplitudes_[12], out, size);
  harmonic_oscillator_[2].Render<1>(f0, &amplitudes_[24], aux, size);
#undef FM1_HARMONIC_UPDATE_AMPLITUDES
}

}  // namespace plaits
#if 1 && FM1_HARMONIC_CACHE_TEST
extern "C" void fm1_harmonic_target_cache_test_stats(
    uint32_t* hits, uint32_t* misses, uint32_t* unavailable,
    uint32_t* state_mismatches) {
  if (hits) *hits = plaits::harmonic_target_cache_hits;
  if (misses) *misses = plaits::harmonic_target_cache_misses;
  if (unavailable) *unavailable = plaits::harmonic_target_cache_unavailable;
  if (state_mismatches) *state_mismatches = plaits::harmonic_target_cache_state_mismatches;
  fprintf(stderr, "harmonic_cache_raw_target_mismatches=%u\n",
          plaits::harmonic_target_cache_raw_target_mismatches);
  fprintf(stderr, "first_cache_state_mismatch index=%u actual=%08x reference=%08x serial=%u hit=%u key=%08x,%08x,%08x\n",
          plaits::harmonic_target_cache_first_index,
          plaits::harmonic_target_cache_first_actual,
          plaits::harmonic_target_cache_first_reference,
          plaits::harmonic_target_cache_first_serial,
          plaits::harmonic_target_cache_first_hit,
          plaits::harmonic_target_cache_first_key[0],
          plaits::harmonic_target_cache_first_key[1],
          plaits::harmonic_target_cache_first_key[2]);
  fprintf(stderr, "first_raw_target_mismatch index=%u actual=%08x reference=%08x count=%u\n",
          plaits::harmonic_target_cache_first_raw_index,
          plaits::harmonic_target_cache_first_raw_actual,
          plaits::harmonic_target_cache_first_raw_reference,
          plaits::harmonic_target_cache_raw_target_mismatches);
}
#endif
