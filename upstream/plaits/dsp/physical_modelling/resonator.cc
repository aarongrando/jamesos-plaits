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
// Resonator, taken from Rings' code but with fixed position.

#include "plaits/dsp/physical_modelling/resonator.h"

#include <algorithm>

#include "stmlib/dsp/cosine_oscillator.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/units.h"

#include "plaits/dsp/dsp.h"
#include "plaits/resources.h"

#include <stdint.h>


#ifndef FM1_MODAL_PITCH_CACHE_RELATIVE_TOLERANCE
#define FM1_MODAL_PITCH_CACHE_RELATIVE_TOLERANCE 0.0005f
#endif


#if 0 && \
    !0
#error "The modal f0-only cache guard requires pitch-tolerant caching"
#endif

namespace plaits {

using namespace std;
using namespace stmlib;

#if defined(TEST) && FM1_MODAL_MULTIRATE_DIAGNOSTICS
uint32_t fm1_modal_test_cache_blocks = 0;
uint32_t fm1_modal_test_low_rate_cache_dispatches = 0;
uint32_t fm1_modal_test_low_rate_cache_fallbacks = 0;
uint32_t fm1_modal_test_low_rate_cache_misses = 0;
uint32_t fm1_modal_test_persistent_direct_cache_hits = 0;
uint64_t fm1_modal_test_mode_input_frames = 0;
uint64_t fm1_modal_test_mode_filter_samples = 0;
uint64_t fm1_modal_test_mode_batches = 0;
uint64_t fm1_modal_test_low_rate_batches = 0;
uint64_t fm1_modal_test_low_rate_covered_frames = 0;
#endif

inline uint32_t FloatBits(float value) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof(bits));
  return bits;
}

PLAITS_COLD_INIT_ATTR void Resonator::Init(float position, int resolution) {
  resolution_ = min(resolution, kMaxNumModes);

  coefficient_cache_valid_ = false;

  
  CosineOscillator amplitudes;
  amplitudes.Init<COSINE_OSCILLATOR_APPROXIMATE>(position);
  
  for (int i = 0; i < resolution; ++i) {
    mode_amplitude_[i] = amplitudes.Next() * 0.25f;
  }
  
  for (int i = 0; i < kMaxNumModes / kModeBatchSize; ++i) {
    mode_filters_[i].Init();
  }
}


inline float NthHarmonicCompensation(int n, float stiffness) {
  float stretch_factor = 1.0f;
  for (int i = 0; i < n - 1; ++i) {
    stretch_factor += stiffness;
    if (stiffness < 0.0f) {
      stiffness *= 0.93f;
    } else {
      stiffness *= 0.98f;
    }
  }
  return 1.0f / stretch_factor;
}

void Resonator::Process(
    float f0,
    float structure,
    float brightness,
    float damping,
    const float* in,
    float* out,
    size_t size) {
  float input_copy[kMaxBlockSize];
  const float* process_input = in;
  if (in == out && size <= kMaxBlockSize) {
    for (size_t i = 0; i < size; ++i) {
      input_copy[i] = in[i];
    }
    process_input = input_copy;
  }
  const float requested_f0 = f0;
  const float requested_structure = structure;
  const float requested_brightness = brightness;
  const float requested_damping = damping;
  const uint32_t key[4] = {
      FloatBits(requested_f0),
      FloatBits(requested_structure),
      FloatBits(requested_brightness),
      FloatBits(requested_damping),
  };

  bool bounded_hit = false;
  // Resolution is fixed by Init, which clears coefficient_cache_valid_.
  // The sample rate is a compile-time constant.
  if (coefficient_cache_valid_) {
    const float source_f0 = coefficient_source_[0];
    const float frequency_tolerance = 0.0001f;
    const bool f0_exact = key[0] == FloatBits(source_f0);
    const bool other_parameters_exact =
        f0_exact &&
        key[2] == FloatBits(coefficient_source_[2]) &&
        key[3] == FloatBits(coefficient_source_[3]);
    const bool structure_verified =
        key[1] == FloatBits(coefficient_source_[1]) ||
        key[1] == verified_structure_;
    const bool raw_parameters_near =
        f0_exact &&
        __builtin_fabsf(requested_structure - coefficient_source_[1]) <= 0.01f &&
        __builtin_fabsf(requested_brightness - coefficient_source_[2]) <= 0.01f &&
        __builtin_fabsf(requested_damping - coefficient_source_[3]) <= 0.01f;
    if (other_parameters_exact && structure_verified) {
      // This exact request has already passed the full mode comparison.
      bounded_hit = true;
    } else if (raw_parameters_near) {
      float stiffness = Interpolate(lut_stiffness, requested_structure, 64.0f);
      float compensated_f0 = requested_f0 * NthHarmonicCompensation(3, stiffness);
      float harmonic = compensated_f0;
      float stretch_factor = 1.0f;
      const float q_sqrt = SemitonesToRatio(requested_damping * 79.7f);
      float q = 500.0f * q_sqrt * q_sqrt;
      float candidate_brightness = requested_brightness;
      candidate_brightness *= 1.0f - requested_structure * 0.3f;
      candidate_brightness *= 1.0f - requested_damping * 0.3f;
      const float q_loss = candidate_brightness *
          (2.0f - candidate_brightness) * 0.85f + 0.15f;
      const float stiffness_decay = stiffness < 0.0f ? 0.93f : 0.98f;
      bounded_hit = true;
      for (int i = 0; i < resolution_; ++i) {
        float mode_frequency = harmonic * stretch_factor;
        if (mode_frequency >= 0.499f) {
          mode_frequency = 0.499f;
        }
        const float mode_q = 1.0f + mode_frequency * q;
        const float cached_f = coefficient_mode_f_[i];
        const float cached_q = coefficient_mode_q_[i];
        const float f_scale = max(__builtin_fabsf(cached_f), 1.0e-8f);
        const float q_scale = max(__builtin_fabsf(cached_q), 1.0f);
        if (__builtin_fabsf(mode_frequency - cached_f) >
                f_scale * frequency_tolerance ||
            __builtin_fabsf(mode_q - cached_q) > q_scale * 0.0005f) {
          bounded_hit = false;
          break;
        }
        // At 0 <= f <= 0.4, passing the frequency test bounds the change
        // in (1 - 2*f) by 0.00008 against an attenuation of at least 0.2.
        // Its relative change is at most 0.0004 before rounding, safely
        // below the 0.0005 gain tolerance. The amplitude is fixed by Init.
        // Negative frequencies take the full check via the sign bit.
        if (FloatBits(cached_f) > FloatBits(0.4f)) {
          const float cached_gain = coefficient_cache_[i].gain;
          const float mode_gain =
              mode_amplitude_[i] * (1.0f - mode_frequency * 2.0f);
          const float gain_scale = max(__builtin_fabsf(cached_gain), 1.0e-4f);
          if (__builtin_fabsf(mode_gain - cached_gain) > gain_scale * 0.0005f) {
            bounded_hit = false;
            break;
          }
        }
        stretch_factor += stiffness;
        stiffness *= stiffness_decay;
        harmonic += compensated_f0;
        q *= q_loss;
      }
      if (bounded_hit && other_parameters_exact) verified_structure_ = key[1];
    }
  }
  // Check the excitation once for all mode batches. If output can overwrite
  // input, later batches must still read the values produced by earlier ones.
  const uintptr_t src = reinterpret_cast<uintptr_t>(process_input);
  const uintptr_t dst = reinterpret_cast<uintptr_t>(out);
  const bool disjoint = (src < dst ? dst - src : src - dst) >= size * sizeof(float);
  uint32_t bits = 0;
  if (disjoint) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(8)
#endif
    for (size_t j = 0; j < size; ++j) bits |= FloatBits(process_input[j]);
  }
  const bool zero_block = disjoint && bits == 0;

  // Reuse the alias-copy space for the common two-sample difference.
  // Partial overlap in a previous block can leave histories out of sync.
  const float* drive = nullptr;
#if FM1_MODAL_DF_KERNEL_RAM
  if (disjoint && process_input != input_copy && size >= 2 &&
      size <= kMaxBlockSize && !(size & 1)) {
    const float x1 = mode_filters_[0].input_x1_;
    const float x2 = mode_filters_[0].input_x2_;
    if (!zero_block || x1 != 0.0f || x2 != 0.0f) {
      int batch = 1;
      for (; batch < resolution_ / kModeBatchSize; ++batch) {
        if (FloatBits(x1) != FloatBits(mode_filters_[batch].input_x1_) ||
            FloatBits(x2) != FloatBits(mode_filters_[batch].input_x2_)) break;
      }
      if (batch >= resolution_ / kModeBatchSize) {
        // Even blocks let both delay taps advance together.
        float prev2 = x2, prev1 = x1;
        for (size_t i = 0; i < size; i += 2) {
          const float a = process_input[i];
          const float b = process_input[i + 1];
          input_copy[i] = a - prev2;
          input_copy[i + 1] = b - prev1;
          prev2 = a;
          prev1 = b;
        }
        drive = input_copy;
      }
    }
  }
#endif
  if (bounded_hit) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Driven direct modes mix in order on hits and misses. Cached
    // decay rounds each pair together, so keep it on the paired path.
    if (drive && size == kMaxBlockSize) {
      const int count = resolution_ / kModeBatchSize;
      int k = 0;
      while (k < count && mode_filters_[k].AllDirect()) ++k;
      if (k == count) {
        ResonatorSvf<kModeBatchSize>::RenderFullBatches(
            mode_filters_, count, coefficient_mode_f_, coefficient_mode_q_,
            mode_amplitude_, coefficient_cache_, process_input, out, drive, true);
        return;
      }
    }
    ResonatorSvf<kModeBatchSize>::RenderCachedBatches(
        mode_filters_, resolution_ / kModeBatchSize, coefficient_cache_,
        process_input, out, size, zero_block, drive);
#else
    for (int batch = 0; batch < resolution_ / kModeBatchSize; ++batch) {
      const int offset = batch * kModeBatchSize;
      mode_filters_[batch].ProcessCached<FILTER_MODE_BAND_PASS, true>(
          &coefficient_cache_[offset], process_input, out, size,
          zero_block, drive);
    }
#endif
    return;
  }
  coefficient_cache_valid_ = false;

  float stiffness = Interpolate(lut_stiffness, structure, 64.0f);
  f0 *= NthHarmonicCompensation(3, stiffness);
  
  float harmonic = f0;
  float stretch_factor = 1.0f;
  float q_sqrt = SemitonesToRatio(damping * 79.7f);
  float q = 500.0f * q_sqrt * q_sqrt;
  brightness *= 1.0f - structure * 0.3f;
  brightness *= 1.0f - damping * 0.3f;
  float q_loss = brightness * (2.0f - brightness) * 0.85f + 0.15f;
  
  // A positive multiplier preserves the stiffness sign.
  const float stiffness_decay = stiffness < 0.0f ? 0.93f : 0.98f;
  auto advance_mode = [&](int i) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    const float frequency = FiniteMin(harmonic * stretch_factor, 0.499f);
    coefficient_mode_f_[i] = frequency;
    coefficient_mode_q_[i] = 1.0f + frequency * q;
    stretch_factor += stiffness;
    stiffness *= stiffness_decay;
    harmonic += f0;
    q *= q_loss;
  };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_MODAL_DF_KERNEL_RAM
  // Keep the harmonic and Q steps together. An incomplete final batch
  // participates in cache checks but contributes no samples.
  for (int i = 0; i < resolution_; ++i) {
    advance_mode(i);
  }
  const int count = resolution_ / kModeBatchSize;
  const bool full = size == kMaxBlockSize && disjoint;
  bool decay = full && zero_block;
  // The drive check already established a common history. For decay,
  // require two positive zeros in every batch, since signed zeros
  // change the state conversion and partial overlap can split histories.
  if (decay) {
    uint32_t history = 0;
    for (int batch = 0; batch < count; ++batch) {
      history |= FloatBits(mode_filters_[batch].input_x1_);
      history |= FloatBits(mode_filters_[batch].input_x2_);
    }
    decay = history == 0;
  }
  if (__builtin_expect(full && (drive || decay), 1)) {
    ResonatorSvf<kModeBatchSize>::RenderFullBatches(
        mode_filters_, count, coefficient_mode_f_, coefficient_mode_q_,
        mode_amplitude_, coefficient_cache_, process_input, out, drive, false);
  } else {
    for (int batch = 0; batch < count; ++batch) {
      const int offset = batch * kModeBatchSize;
      float mode_a[kModeBatchSize];
      for (int j = 0; j < kModeBatchSize; ++j) {
        mode_a[j] = mode_amplitude_[offset + j] *
            (1.0f - coefficient_mode_f_[offset + j] * 2.0f);
      }
      mode_filters_[batch].ProcessAndCache<FILTER_MODE_BAND_PASS, true>(
          &coefficient_mode_f_[offset], &coefficient_mode_q_[offset],
          mode_a, process_input, out, size, &coefficient_cache_[offset],
          zero_block, drive);
    }
  }
#else
  float mode_a[kModeBatchSize];
  int offset = 0;
  for (int batch = 0; batch < resolution_ / kModeBatchSize; ++batch) {
    for (int j = 0; j < kModeBatchSize; ++j) {
      advance_mode(offset + j);
      mode_a[j] = mode_amplitude_[offset + j] *
          (1.0f - coefficient_mode_f_[offset + j] * 2.0f);
    }
    mode_filters_[batch].ProcessAndCache<FILTER_MODE_BAND_PASS, true>(
        &coefficient_mode_f_[offset], &coefficient_mode_q_[offset],
        mode_a, process_input, out, size, &coefficient_cache_[offset],
        zero_block, drive);
    offset += kModeBatchSize;
  }
  // An incomplete batch contributes to the cache checks only.
  for (int i = offset; i < resolution_; ++i) {
    advance_mode(i);
  }
#endif

  verified_structure_ = key[1];
  coefficient_source_[0] = requested_f0;
  coefficient_source_[1] = requested_structure;
  coefficient_source_[2] = requested_brightness;
  coefficient_source_[3] = requested_damping;
  coefficient_cache_valid_ = true;
}

}  // namespace plaits
