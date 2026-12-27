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

#ifndef PLAITS_DSP_PHYSICAL_MODELLING_RESONATOR_H_
#define PLAITS_DSP_PHYSICAL_MODELLING_RESONATOR_H_

#include "plaits/dsp/dsp.h"
#include "stmlib/dsp/filter.h"

// Kernels for one 12-frame control interval, laid out for the R3 registers.
// They give the same output as ResonatorSvf::Process.
#ifndef PLAITS_RESONATOR_BLOCK_KERNELS
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#define PLAITS_RESONATOR_BLOCK_KERNELS 1
#else
#define PLAITS_RESONATOR_BLOCK_KERNELS 0
#endif
#endif

// The time goes into the assembly. Keep the code around it small.
#if PLAITS_RESONATOR_BLOCK_KERNELS
#define PLAITS_MODAL_SMALL __attribute__((minsize))
#else
#define PLAITS_MODAL_SMALL
#endif

namespace plaits {

const int kMaxNumModes = 24;
const int kModeBatchSize = 4;

// Keep the two integrators in Plaits' coordinates, even when the controls
// change. Converting a ringing filter to and from a direct recurrence loses
// precision in the low modes.
template<int num_modes>
class ResonatorSvf {
  struct Mode;

 public:
  ResonatorSvf() { }

  __attribute__((noinline, minsize)) void Init() {
    for (int i = 0; i < kStoredModes; ++i) {
      mode_[i].state_1 = mode_[i].state_2 = 0.0f;
    }
  }

  bool IsZero() const {
    for (int i = 0; i < num_modes; ++i) {
      if (mode_[i].state_1 != 0.0f || mode_[i].state_2 != 0.0f) return false;
    }
    return true;
  }

  inline void Set(int i, float frequency, float q, float gain) {
    const float g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(frequency);
    const float r = 1.0f / q;
    Mode& m = mode_[i];
    m.g = g;
    m.r_plus_g = r + g;
    m.h = 1.0f / (1.0f + r * g + g * g);
    m.gain = gain;
  }

  // Render batch_size modes, starting from the given one.
  template<stmlib::FilterMode mode, bool add, int batch_size>
  void Process(int first, const float* in, float* out, size_t size) {
    Mode* const m = &mode_[first];
    float s1[batch_size], s2[batch_size];
    for (int i = 0; i < batch_size; ++i) {
      s1[i] = m[i].state_1;
      s2[i] = m[i].state_2;
    }
    while (size--) {
      const float input = *in++;
      float sum = 0.0f;
      for (int i = 0; i < batch_size; ++i) {
        const float hp = (input - m[i].r_plus_g * s1[i] - s2[i]) * m[i].h;
        const float g_hp = m[i].g * hp;
        const float bp = g_hp + s1[i];
        s1[i] = g_hp + bp;
        const float g_bp = m[i].g * bp;
        const float lp = g_bp + s2[i];
        s2[i] = g_bp + lp;
        sum += m[i].gain * (mode == stmlib::FILTER_MODE_LOW_PASS ? lp : bp);
      }
      if (add) {
        *out++ += sum;
      } else {
        *out++ = sum;
      }
    }
    for (int i = 0; i < batch_size; ++i) {
      m[i].state_1 = s1[i];
      m[i].state_2 = s2[i];
    }
  }

#if PLAITS_RESONATOR_BLOCK_KERNELS
  // Partial sums, and what the R3 kernel cannot keep in registers. The
  // caller owns it: a local one is promoted to registers, which then spill.
  struct Scratch {
    float partial[kBlockSize];
    uint32_t quiet;
    void* end;
  };

  // Add the band-pass outputs of whole batches of modes, from first up to
  // last, over one control interval. Modes whose first state has every bit
  // of a nonzero quiet mask do not need the input. With direct set, the
  // output starts from the first batch instead of its present contents, and
  // the range must hold at least two batches.
  template<int batch_size>
  void ProcessBlock(const float* in, Scratch* scratch, float* out,
                    uint32_t quiet, uint32_t direct,
                    Mode* first, Mode* last) {
    if (direct) {
      for (size_t i = 0; i < kBlockSize; ++i) out[i] = 0.0f;
    }
    ProcessShort<batch_size>(
        in, scratch->partial, out, kBlockSize, first - mode_, last - mode_);
  }

  // Advance the modes from first up to last over one control interval without
  // their outputs. Returns the end of the modes with new states, or first if
  // every state is as before.
  Mode* Advance(const float* in, Mode* first, Mode* last) {
    Mode* moving = first;
    for (Mode* m = first; m < last; ++m) {
      const float s1 = m->state_1;
      const float s2 = m->state_2;
      for (size_t n = 0; n < kBlockSize; ++n) {
        const float hp =
            (in[n] - m->r_plus_g * m->state_1 - m->state_2) * m->h;
        const float g_hp = m->g * hp;
        const float bp = g_hp + m->state_1;
        m->state_1 = g_hp + bp;
        const float g_bp = m->g * bp;
        const float lp = g_bp + m->state_2;
        m->state_2 = g_bp + lp;
      }
      if (__builtin_memcmp(&s1, &m->state_1, sizeof(s1)) ||
          __builtin_memcmp(&s2, &m->state_2, sizeof(s2))) {
        moving = m + 1;
      }
    }
    return moving;
  }

  // Up to one control interval. The partial sums keep the additions of
  // each batch in the order used by Process.
  template<int batch_size>
  __attribute__((noinline, minsize)) void ProcessShort(
      const float* in, float* partial, float* out, size_t size,
      int first = 0, int last = num_modes) {
#pragma clang loop unroll(disable)
    for (int i = first; i < last; ++i) {
      Mode* const m = &mode_[i];
      float s1 = m->state_1;
      float s2 = m->state_2;
#pragma clang loop unroll(disable)
      for (size_t n = 0; n < size; ++n) {
        const float hp = (in[n] - m->r_plus_g * s1 - s2) * m->h;
        const float g_hp = m->g * hp;
        const float bp = g_hp + s1;
        s1 = g_hp + bp;
        const float g_bp = m->g * bp;
        const float lp = g_bp + s2;
        s2 = g_bp + lp;
        float sum = m->gain * bp;
        if (i % batch_size) sum = partial[n] + sum;
        partial[n] = sum;
        if (i % batch_size == batch_size - 1) out[n] = sum + out[n];
      }
      m->state_1 = s1;
      m->state_2 = s2;
    }
  }

  // Low-pass response of the first mode, at unit gain, to an impulse on the
  // first sample. Each bound receives a number that no later output exceeds
  // if there is no further input. Stops after an interval that leaves the
  // states as they were, and returns how many repeat it, itself included.
  size_t ProcessClicks(
      float impulse, float* out, uint32_t* bounds, size_t blocks) {
    for (; blocks; --blocks) {
      const float s1 = mode_[0].state_1;
      const float s2 = mode_[0].state_2;
      const float bound = fabsf(s1) + fabsf(s2);
      __builtin_memcpy(bounds++, &bound, sizeof(bound));
      for (size_t n = 0; n < kBlockSize; ++n) out[n] = 0.0f;
      out[0] = impulse;
      Process<stmlib::FILTER_MODE_LOW_PASS, false, 1>(0, out, out, kBlockSize);
      out += kBlockSize;
      if (impulse == 0.0f &&
          !__builtin_memcmp(&s1, &mode_[0].state_1, sizeof(s1)) &&
          !__builtin_memcmp(&s2, &mode_[0].state_2, sizeof(s2))) {
        break;
      }
      impulse = 0.0f;
    }
    return blocks;
  }
#endif

 private:
  struct Mode {
    float g, r_plus_g, h, gain;
    float state_1, state_2;
  };

  friend class Resonator;
  // The R3 quiet loop prefetches four state_1 values while finishing
  // a batch. Give its last prefetch a full batch inside the array. These
  // extra states never enter the filter or the sum.
#if PLAITS_RESONATOR_BLOCK_KERNELS && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static constexpr int kStoredModes =
      num_modes == kMaxNumModes ? num_modes + kModeBatchSize : num_modes;
#else
  static constexpr int kStoredModes = num_modes;
#endif
  Mode mode_[kStoredModes];

  DISALLOW_COPY_AND_ASSIGN(ResonatorSvf);
};

class Resonator {
 public:
  Resonator() { }

  // The engine prepared the first value. Advance at 12-frame boundaries
  // even in a long request with no changes to the external controls.
  struct StructureRamp {
    float* current;
    float target;
    float smoothing;
    inline __attribute__((always_inline)) float Next() const {
      *current += smoothing * (target - *current);
      return *current;
    }
  };

  void Init(float position, int resolution);
#if !PLAITS_RESONATOR_BLOCK_KERNELS
  void Process(
      float f0,
      float structure,
      float brightness,
      float damping,
      const float* in,
      float* out,
      size_t size,
      const StructureRamp* ramp = nullptr);
#else
  // The whole request, together with the click that drives it, in control
  // intervals. This replaces the contents of the output. With a null exciter
  // the input is ready, any size will do, and the output is added to.
  void ProcessBlocks(
      float f0,
      float structure,
      float brightness,
      float damping,
      ResonatorSvf<1>* exciter,
      float impulse,
      float* in,
      float* out,
      size_t size,
      const StructureRamp* ramp);
#endif

 private:
#if PLAITS_RESONATOR_BLOCK_KERNELS
  // The kernels leave no registers to save around a call.
  inline __attribute__((always_inline)) void SetCoefficients(
      float f0, float structure, float brightness, float damping, float q);
#else
  __attribute__((noinline)) void SetCoefficients(
      float f0, float structure, float brightness, float damping, float q);
#endif

  int resolution_;
  float mode_amplitude_[kMaxNumModes];
  ResonatorSvf<kMaxNumModes> mode_filters_;

  bool coefficient_cache_valid_;
  float f0_, structure_, brightness_, damping_;

  DISALLOW_COPY_AND_ASSIGN(Resonator);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_MODELLING_RESONATOR_H_
