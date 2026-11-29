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
  const uint32_t key[6] = {
      FloatBits(requested_f0),
      FloatBits(requested_structure),
      FloatBits(requested_brightness),
      FloatBits(requested_damping),
      static_cast<uint32_t>(resolution_),
      static_cast<uint32_t>(kSampleRateHz),
  };

  bool bounded_hit = false;
  if (coefficient_cache_valid_ &&
      static_cast<uint32_t>(resolution_) == key[4] &&
      coefficient_cache_rate_hz_ == key[5]) {
    const float source_f0 = coefficient_source_[0];
    const float frequency_tolerance = 0.0001f;
    const bool f0_near = FloatBits(requested_f0) == FloatBits(source_f0);
    const bool raw_parameters_exact =
        FloatBits(requested_f0) == FloatBits(source_f0) &&
        FloatBits(requested_structure) == FloatBits(coefficient_source_[1]) &&
        FloatBits(requested_brightness) == FloatBits(coefficient_source_[2]) &&
        FloatBits(requested_damping) == FloatBits(coefficient_source_[3]);
    const bool raw_parameters_near =
        f0_near &&
        __builtin_fabsf(requested_structure - coefficient_source_[1]) <= 0.01f &&
        __builtin_fabsf(requested_brightness - coefficient_source_[2]) <= 0.01f &&
        __builtin_fabsf(requested_damping - coefficient_source_[3]) <= 0.01f;
    if (raw_parameters_exact) {
      // Exact raw inputs imply the entire derived coefficient vector matches;
      // skip reconstructing and checking every mode on the common steady path.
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
      bounded_hit = true;
      for (int i = 0; i < resolution_; ++i) {
        float mode_frequency = harmonic * stretch_factor;
        if (mode_frequency >= 0.499f) {
          mode_frequency = 0.499f;
        }
        const float mode_attenuation = 1.0f - mode_frequency * 2.0f;
        const float mode_gain = mode_amplitude_[i] * mode_attenuation;
        const float mode_q = 1.0f + mode_frequency * q;
        const float cached_f = coefficient_mode_f_[i];
        const float cached_q = coefficient_mode_q_[i];
        const float cached_gain = coefficient_cache_[i].gain;
        const float f_scale = max(__builtin_fabsf(cached_f), 1.0e-8f);
        const float q_scale = max(__builtin_fabsf(cached_q), 1.0f);
        const float gain_scale = max(__builtin_fabsf(cached_gain), 1.0e-4f);
        if (__builtin_fabsf(mode_frequency - cached_f) >
                f_scale * frequency_tolerance ||
            __builtin_fabsf(mode_q - cached_q) > q_scale * 0.0005f ||
            __builtin_fabsf(mode_gain - cached_gain) > gain_scale * 0.0005f) {
          bounded_hit = false;
          break;
        }
        stretch_factor += stiffness;
        if (stiffness < 0.0f) {
          stiffness *= 0.93f;
        } else {
          stiffness *= 0.98f;
        }
        harmonic += compensated_f0;
        q *= q_loss;
      }
    }
  }
  if (bounded_hit) {
    // Check the excitation once for all mode batches. If output can overwrite
    // input, later batches must still read the values produced by earlier ones.
    const uintptr_t src = reinterpret_cast<uintptr_t>(process_input);
    const uintptr_t dst = reinterpret_cast<uintptr_t>(out);
    const bool disjoint = (src < dst ? dst - src : src - dst) >= size * sizeof(float);
    uint32_t bits = 0;
    if (disjoint) {
      for (size_t j = 0; j < size; ++j) bits |= FloatBits(process_input[j]);
    }
    const bool zero_block = disjoint && bits == 0;
    for (int batch = 0; batch < resolution_ / kModeBatchSize; ++batch) {
      const int offset = batch * kModeBatchSize;
      mode_filters_[batch].ProcessCached<FILTER_MODE_BAND_PASS, true>(
          &coefficient_cache_[offset], process_input, out, size
          , zero_block
          );
    }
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
  
  float mode_q[kModeBatchSize];
  float mode_f[kModeBatchSize];
  float mode_a[kModeBatchSize];
  int batch_counter = 0;
  
  ResonatorSvf<kModeBatchSize>* batch_processor = &mode_filters_[0];
  
  
  for (int i = 0; i < resolution_; ++i) {
    float mode_frequency = harmonic * stretch_factor;
    if (mode_frequency >= 0.499f) {
      mode_frequency = 0.499f;
    }
    const float mode_attenuation = 1.0f - mode_frequency * 2.0f;

    
    mode_f[batch_counter] = mode_frequency;
    mode_q[batch_counter] = 1.0f + mode_frequency * q;
    mode_a[batch_counter] = mode_amplitude_[i] * mode_attenuation;
    coefficient_mode_f_[i] = mode_frequency;
    coefficient_mode_q_[i] = mode_q[batch_counter];
    ++batch_counter;
    
    if (batch_counter == kModeBatchSize) {
      batch_counter = 0;
      const int offset = (i + 1) - kModeBatchSize;
      batch_processor->ProcessAndCache<FILTER_MODE_BAND_PASS, true>(
          mode_f, mode_q, mode_a, process_input, out, size,
          &coefficient_cache_[offset]);
      ++batch_processor;
    }
    
    stretch_factor += stiffness;
    if (stiffness < 0.0f) {
      // Make sure that the partials do not fold back into negative frequencies.
      stiffness *= 0.93f;
    } else {
      // This helps adding a few extra partials in the highest frequencies.
      stiffness *= 0.98f;
    }
    harmonic += f0;
    q *= q_loss;
  }


  coefficient_cache_rate_hz_ = key[5];
  coefficient_source_[0] = requested_f0;
  coefficient_source_[1] = requested_structure;
  coefficient_source_[2] = requested_brightness;
  coefficient_source_[3] = requested_damping;
  coefficient_cache_valid_ = true;
}

}  // namespace plaits
