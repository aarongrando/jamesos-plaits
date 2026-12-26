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
// Extended Karplus-Strong, with all the niceties from Rings.

#include "plaits/dsp/physical_modelling/string_voice.h"

#include <algorithm>

#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"  // plaits_config.h

namespace plaits {

using namespace std;
using namespace stmlib;

__attribute__((minsize, noinline)) void StringVoice::Init(BufferAllocator* allocator) {
  excitation_filter_.Init();
  string_.Init(allocator);
  remaining_noise_samples_ = 0;
  excitation_held_ = true;
  constant_excitation_ = 0.0f;
  fill(held_input_, held_input_ + kStringRunSize, 0.0f);
}

void StringVoice::Reset() {
  string_.Reset();
}

void StringVoice::RenderPrepared(
    bool trigger,
    float f0,
    const String::Parameters& controls,
    float* temp,
    float* out,
    float* aux,
    size_t size) {
  const float brightness = controls.brightness;
  if (trigger) {
    excitation_held_ = false;
    const float range = 72.0f;
    const float f = 4.0f * f0;
    const float cutoff = min(
        f * SemitonesToRatio((brightness * (2.0f - brightness) - 0.5f) * range),
        0.499f);
    const float q = 0.5f;
    remaining_noise_samples_ = static_cast<size_t>(1.0f / f0);
    excitation_filter_.set_f_q<FREQUENCY_DIRTY>(cutoff, q);
  }

  if (excitation_held_) {
    const float sample = constant_excitation_;
    // When another string is still being excited, reuse this one's
    // constant filter output just as RenderHeld does for leading settled
    // voices. The silent filter still leaves the auxiliary sum untouched.
    if (size <= kStringRunSize) {
      temp = held_input_;
    } else {
      std::fill(temp, temp + size, sample);
    }
    if (sample != 0.0f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
      for (size_t n = 0; n < size; ++n) {
        aux[n] += sample;
      }
    }
  } else if (remaining_noise_samples_) {
    size_t noise_samples = min(remaining_noise_samples_, size);
    remaining_noise_samples_ -= noise_samples;
    size_t tail = size - noise_samples;
    float* start = temp;
    // No other random draws interleave with this burst. Take the same
    // sequence locally, avoiding a core lookup for each sample.
    uint32_t rng = Random::state();
    while (noise_samples--) {
      rng = rng * 1664525u + 1013904223u;
      *start++ = 2.0f * (static_cast<float>(rng) / 4294967296.0f) - 1.0f;
    }
    Random::Seed(rng);
    while (tail--) {
      *start++ = 0.0f;
    }
    excitation_filter_.ExciteLowPass<true>(temp, aux, size);
  } else {
    excitation_held_ = excitation_filter_.ExciteLowPass<false>(
        temp, aux, size, &constant_excitation_);
    if (excitation_held_) {
      fill(held_input_, held_input_ + kStringRunSize, constant_excitation_);
    }
  }

  string_.Process(f0, controls, temp, out, size);
}

}  // namespace plaits
