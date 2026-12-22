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

#include "plaits_config.h"



// Store the four cached TPT coefficients per mode in one compact record.
// This keeps cache size unchanged while reducing mode-first pointer setup.

// Keep the two prior input samples in scalar registers in the persistent
// cache-hit loop, avoiding its per-sample lag-history branch and second load.
#if 1 != 0 && \
    1 != 1
#error "FM1_MODAL_STREAMED_INPUT_HISTORY must be 0 or 1"
#endif

// States below these magnitudes are flushed. Two small delays bound the
// amplitude of the slowest direct mode to about 1e-7, far below one 16-bit
// step. Modes at rest cost nothing while the excitation is silent.
#ifndef FM1_MODAL_DIRECT_DEAD_STATE
#define FM1_MODAL_DIRECT_DEAD_STATE 1.0e-9f
#endif
#ifndef FM1_MODAL_EXCITER_DEAD_STATE
#define FM1_MODAL_EXCITER_DEAD_STATE 1.0e-9f
#endif

#ifndef FM1_MODAL_CUBIC_TAN_MAX_HZ
#define FM1_MODAL_CUBIC_TAN_MAX_HZ 4000
#endif


#ifndef FM1_MODAL_MULTIRATE_LOW_MODE_CUTOFF_HZ
#define FM1_MODAL_MULTIRATE_LOW_MODE_CUTOFF_HZ 4000
#endif

// Experimental alternative: square the full-rate poles, then solve for the
// equivalent half-rate TPT coefficients.

// Experimental transition policy: on a coefficient-cache miss, process the
// block at the native source rate and prepare half-rate coefficients for a
// later exact cache hit. This keeps fast-changing controls at native cadence.


#if 0 && \
    !0
#error "Validated rate-2 reuse requires stable-cache-only mode"
#endif

#if 0 && \
    (!0 || !1 || \
     !(0 || 1))
#error "Stable-cache Modal rate 2 requires multirate mode and AoS coefficient caching"
#endif




// Experimental second-order direct-form resonator. The transfer function is
// algebraically equivalent to the TPT SVF, but uses a shorter recurrence.
/* Move only the call-free direct recurrence to the standard executable bank. */
#ifndef FM1_MODAL_DF_KERNEL_RAM
#define FM1_MODAL_DF_KERNEL_RAM 1
#endif
#if FM1_MODAL_DF_KERNEL_RAM && defined(FM1_DEVICE)
#define FM1_MODAL_DF_KERNEL_CODE __attribute__((noinline, section(".ram_audio.modal_kernel")))
#else
#define FM1_MODAL_DF_KERNEL_CODE __attribute__((noinline))
#endif


// Use the direct recurrence only in a bounded stable region. Outside
// it, retain the original TPT state-variable implementation. Keep the
// existing TPT/DF state remapping on coefficient changes and mode transitions.
#ifndef FM1_MODAL_HYBRID_DIRECT_FORM_MIN_HZ
#define FM1_MODAL_HYBRID_DIRECT_FORM_MIN_HZ 100.0f
#endif
#ifndef FM1_MODAL_HYBRID_DIRECT_FORM_MAX_TAN
#define FM1_MODAL_HYBRID_DIRECT_FORM_MAX_TAN 6.0f
#endif
#ifndef FM1_MODAL_HYBRID_DIRECT_FORM_MAX_Q
#define FM1_MODAL_HYBRID_DIRECT_FORM_MAX_Q 2048.0f
#endif
#ifndef FM1_MODAL_HYBRID_DIRECT_FORM_MIN_TAN_R
#define FM1_MODAL_HYBRID_DIRECT_FORM_MIN_TAN_R 1.0e-5f
#endif


// The multirate path can use the existing bounded coefficient cache and
// paired direct-form kernel; it does not depend on the legacy TPT-only path.

#if 1 && \
    (!1 || \
     !1 || \
     !(0 || 1))
#error "Persistent modal float cache-hit path requires hybrid direct form and coefficient caching"
#endif



#if 1 && \
    !(0 || 1)
#error "Modal cache AoS requires the exact or bounded coefficient cache"
#endif

#if 0 || 1 || \
    0
#include <stdint.h>
#endif

#include "stmlib/dsp/filter.h"
#include "plaits/dsp/dsp.h"

namespace plaits {

#if defined(TEST) && FM1_MODAL_MULTIRATE_DIAGNOSTICS
extern uint32_t fm1_modal_test_cache_blocks;
extern uint32_t fm1_modal_test_low_rate_cache_dispatches;
extern uint32_t fm1_modal_test_low_rate_cache_fallbacks;
extern uint32_t fm1_modal_test_low_rate_cache_misses;
extern uint32_t fm1_modal_test_persistent_direct_cache_hits;
extern uint64_t fm1_modal_test_mode_input_frames;
extern uint64_t fm1_modal_test_mode_filter_samples;
extern uint64_t fm1_modal_test_mode_batches;
extern uint64_t fm1_modal_test_low_rate_batches;
extern uint64_t fm1_modal_test_low_rate_covered_frames;
#endif

const int kMaxNumModes = 24;
const int kModeBatchSize = 4;

struct ModalCachedCoefficients {
  float g;
  float r_plus_g;
  float h;
  float gain;
};

static_assert(sizeof(ModalCachedCoefficients) == 4 * sizeof(float),
              "modal AoS cache must preserve the existing 4-float stride");

// We render 4 modes simultaneously since there are enough registers to hold
// all state variables.
template<int batch_size>
class ResonatorSvf {
 public:
  ResonatorSvf() { }
  ~ResonatorSvf() { }
  
  void Init() {
    for (int i = 0; i < batch_size; ++i) {
      state_1_[i] = state_2_[i] = 0.0f;
    }
    input_x1_ = input_x2_ = 0.0f;
    for (int i = 0; i < batch_size; ++i) {
      direct_y1_[i] = direct_y2_[i] = 0.0f;
      direct_state_valid_[i] = false;
      direct_transform_valid_[i] = false;
    }
  }

  // True when every integrator state is zero: with all-zero input the filter
  // then outputs zeros and stays in this state (batch_size 1 callers only).
  bool IsZeroTptState() const {
    for (int i = 0; i < batch_size; ++i) {
      if (state_1_[i] != 0.0f || state_2_[i] != 0.0f) return false;
    }
    return true;
  }

  template<stmlib::FilterMode mode, bool add>
  void Process(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size
      ) {
    ProcessInternal<mode, add, false, false>(
        f, q, gain, in, out, size, NULL, NULL, NULL, NULL
        );
  }

  template<stmlib::FilterMode mode, bool add>
  void ProcessAndCache(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      float* cached_g,
      float* cached_r_plus_g,
      float* cached_h,
      float* cached_gain
      ) {
    ProcessInternal<mode, add, true, false>(
        f, q, gain, in, out, size,
        cached_g, cached_r_plus_g, cached_h, cached_gain
        );
  }

  template<stmlib::FilterMode mode, bool add>
  void ProcessCached(
      float* cached_g,
      float* cached_r_plus_g,
      float* cached_h,
      float* cached_gain,
      const float* in,
      float* out,
      size_t size
      ) {
    if (batch_size == kModeBatchSize && size <= kMaxBlockSize &&
        TryProcessCachedDirectForm<mode, add>(
            cached_gain, in, out, size)) return;
    ProcessInternal<mode, add, false, true>(
        NULL, NULL, NULL, in, out, size,
        cached_g, cached_r_plus_g, cached_h, cached_gain
        );
  }

  // The resonator owns a packed coefficient cache. Feed it directly to
  // the paired path so no intermediate arrays travel through the hot loop.
  template<stmlib::FilterMode mode, bool add>
  void ProcessAndCache(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      ModalCachedCoefficients* cached, bool zero_block = false) {
    ProcessAndCache<mode, add>(
        f, q, gain, in, out, size, cached, zero_block, nullptr);
  }

  template<stmlib::FilterMode mode, bool add>
  void ProcessCached(
      const ModalCachedCoefficients* cached,
      const float* in,
      float* out,
      size_t size, bool zero_block = false) {
    ProcessCached<mode, add>(
        cached, in, out, size, zero_block, nullptr);
  }

 private:
  friend class Resonator;

  // Only Resonator supplies a shared drive. It is disjoint from the
  // output and spans an even number of samples.
  template<stmlib::FilterMode mode, bool add>
  __attribute__((always_inline)) inline void ProcessAndCache(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      ModalCachedCoefficients* cached, bool zero_block,
      const float* drive) {
    if (__builtin_expect(
            mode == stmlib::FILTER_MODE_BAND_PASS && in != out &&
            batch_size == kModeBatchSize && size <= kMaxBlockSize, 1)) {
      ProcessHybridDirectFormPaired<mode, add, true>(
          f, q, gain, in, out, size, nullptr, cached, zero_block, drive);
      return;
    }
    float cached_g[batch_size];
    float cached_r_plus_g[batch_size];
    float cached_h[batch_size];
    float cached_gain[batch_size];
    ProcessInternal<mode, add, true, false>(
        f, q, gain, in, out, size,
        cached_g, cached_r_plus_g, cached_h, cached_gain, zero_block);
    for (int i = 0; i < batch_size; ++i) {
      cached[i].g = cached_g[i];
      cached[i].r_plus_g = cached_r_plus_g[i];
      cached[i].h = cached_h[i];
      cached[i].gain = cached_gain[i];
    }
  }

  template<stmlib::FilterMode mode, bool add>
  __attribute__((always_inline)) inline void ProcessCached(
      const ModalCachedCoefficients* cached,
      const float* in,
      float* out,
      size_t size, bool zero_block,
      const float* drive) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // A zero block has disjoint buffers and contains only +0. If the
    // two delays already hold +0, no input history needs updating.
    if (add && batch_size == kModeBatchSize && size == kMaxBlockSize &&
        zero_block && (Bits(input_x1_) | Bits(input_x2_)) == 0 &&
        AllDirect()) {
      RenderCachedDecay(cached, out);
      return;
    }
#endif
    if (batch_size == kModeBatchSize && size <= kMaxBlockSize &&
        TryProcessCachedDirectForm<mode, add>(
            cached, in, out, size, zero_block, drive)) return;
    if (__builtin_expect(
            mode == stmlib::FILTER_MODE_BAND_PASS && in != out &&
            batch_size == kModeBatchSize && size <= kMaxBlockSize, 1)) {
      ProcessHybridDirectFormPaired<mode, add, true>(
          nullptr, nullptr, nullptr, in, out, size, cached, nullptr,
          zero_block, drive);
      return;
    }
    float cached_g[batch_size];
    float cached_r_plus_g[batch_size];
    float cached_h[batch_size];
    float cached_gain[batch_size];
    for (int i = 0; i < batch_size; ++i) {
      cached_g[i] = cached[i].g;
      cached_r_plus_g[i] = cached[i].r_plus_g;
      cached_h[i] = cached[i].h;
      cached_gain[i] = cached[i].gain;
    }
    ProcessInternal<mode, add, false, true>(
        NULL, NULL, NULL, in, out, size,
        cached_g, cached_r_plus_g, cached_h, cached_gain, zero_block);
  }

  struct DirectStateTransform {
    float m0;
    float m1;
    float n0;
    float n1;
    float beta;
    float determinant_inverse;

    // The input coefficient is exactly the negative of the state term.
    float alpha() const { return -m1; }
  };


  // Runs for each mode of the block. Compilers that weigh calls by their
  // size leave this out of line.
  __attribute__((always_inline)) inline bool ComputeDirectStateTransform(
      float g,
      float r_plus_g,
      float h,
      DirectStateTransform* transform, bool bounded = false) const {
    // Closed-form backward observability map of the same TPT bandpass.
    // This only changes transform construction; the TPT fallback remains.
    const float r = r_plus_g - g;
    const float gg = g * g;
    const float rg = r * g;
    const float e = 1.0f - rg + gg;
    if (__builtin_expect(!bounded, 0) &&
        (!__builtin_isfinite(e) || !__builtin_isfinite(g) ||
         g <= 0.0f || __builtin_fabsf(e * h) < 1.0e-12f))
      return false;
    const float inv_e = 1.0f / e;
    const float inv_e2 = inv_e * inv_e;
    const float determinant = 2.0f * g * inv_e2;
    if (__builtin_expect(!bounded, 0) && (!__builtin_isfinite(determinant) ||
        __builtin_fabsf(determinant) < 1.0e-7f))
      return false;
    transform->m0 = inv_e;
    transform->m1 = g * inv_e;
    transform->n0 = (1.0f + rg - 3.0f * gg) * inv_e2;
    transform->n1 = g * (3.0f - rg - gg) * inv_e2;
    transform->beta = -2.0f * g * (1.0f - gg) * inv_e2;
    transform->determinant_inverse = 1.0f / determinant;
    return bounded || __builtin_isfinite(transform->determinant_inverse);
  }

  void TptStateToDirectState(
      const DirectStateTransform& transform,
      float state_1,
      float state_2,
      float input_x1,
      float input_x2,
      float* output_y1,
      float* output_y2) const {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
    *output_y1 = transform.m0 * state_1 + transform.m1 * state_2 +
        transform.alpha() * input_x1;
    *output_y2 = transform.n0 * state_1 + transform.n1 * state_2 +
        transform.beta * input_x1 + transform.alpha() * input_x2;
  }

  template<bool zero_history = false>
  void DirectStateToTptState(
      const DirectStateTransform& transform,
      float output_y1,
      float output_y2,
      float input_x1,
      float input_x2,
      float* state_1,
      float* state_2) const {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
    // With zero delayed inputs the only possible difference in z1 or
    // z2 is a signed zero. Recovery flushes both tiny states to +0.
    const float z1 = zero_history ? output_y1 :
        output_y1 - transform.alpha() * input_x1;
    const float z2 = zero_history ? output_y2 : output_y2 -
        (transform.beta * input_x1 + transform.alpha() * input_x2);
#else
    const float z1 = output_y1 - transform.alpha() * input_x1;
    const float z2 = output_y2 - transform.beta * input_x1 -
        transform.alpha() * input_x2;
#endif
    *state_1 = (z1 * transform.n1 - transform.m1 * z2) *
        transform.determinant_inverse;
    *state_2 = (transform.m0 * z2 - z1 * transform.n0) *
        transform.determinant_inverse;
  }

#if 0 && 1 && \
    1
 public:
  bool BuildRate2Coefficients(
      float full_g, float full_r_plus_g, float full_h,
      float* g, float* r_plus_g, float* h,
      float* b0, float* a1, float* a2) const {
    const float full_g_squared = full_g * full_g;
    const float full_common =
        2.0f * full_h * full_g * full_r_plus_g;
    const float full_doubled_term = 2.0f * full_h * full_g_squared;
    const float full_a1 = -2.0f + full_common + full_doubled_term;
    const float full_a2 = 1.0f - full_common + full_doubled_term;
    // The denominator poles at half the source rate are exact squares of the
    // full-rate poles. Solve the TPT parameters from those coefficients.
    const float rate2_a1 = 2.0f * full_a2 - full_a1 * full_a1;
    const float rate2_a2 = full_a2 * full_a2;
    const float hg2 = 0.25f * (1.0f + rate2_a1 + rate2_a2);
    const float hgr = 0.5f * (1.0f - rate2_a2);
    const float solved_h = 1.0f - hg2 - hgr;
    if (!(hg2 > 0.0f) || !(solved_h > 0.0f) ||
        !__builtin_isfinite(rate2_a1) ||
        !__builtin_isfinite(rate2_a2) ||
        !__builtin_isfinite(solved_h)) return false;
    const float solved_g = __builtin_sqrtf(hg2 / solved_h);
    if (!(solved_g > 0.0f) || !__builtin_isfinite(solved_g)) return false;
    const float solved_r = hgr / (solved_h * solved_g);
    *g = solved_g;
    *r_plus_g = solved_r + solved_g;
    *h = solved_h;
    *b0 = solved_g * solved_h;
    *a1 = rate2_a1;
    *a2 = rate2_a2;
    return __builtin_isfinite(*g) && __builtin_isfinite(*r_plus_g) &&
        __builtin_isfinite(*h) && __builtin_isfinite(*b0) &&
        __builtin_isfinite(*a1) && __builtin_isfinite(*a2);
  }


  // A cache miss can enter the half-rate path only when every mode in the
  // batch has a stable direct-form rate-2 realization and finite state map.
  // Otherwise the caller keeps the whole batch on the original full-rate path.
  bool CanBuildRate2(const float* f, const float* q) {
    const float minimum_tan =
        1.01f * M_PI_F * FM1_MODAL_HYBRID_DIRECT_FORM_MIN_HZ / kSampleRate;
    for (int i = 0; i < batch_size; ++i) {
      float full_g;
#if FM1_MODAL_CUBIC_TAN_MAX_HZ > 0
      if (batch_size == kModeBatchSize &&
          f[i] < static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) /
              kSampleRate) {
        const float f2 = f[i] * f[i];
        const float f_max =
            static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) / kSampleRate;
        const float cubic = (M_PI_POW_3 / 3.0f) +
            0.88f * (2.0f * M_PI_POW_5 / 15.0f) * f_max * f_max;
        full_g = f[i] * (M_PI_F + f2 * cubic);
      } else {
        full_g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
      }
#else
      full_g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
#endif
      const float reciprocal_q = stmlib::PositiveReciprocal(q[i]);
      if (!__builtin_isfinite(full_g) ||
          !__builtin_isfinite(reciprocal_q)) return false;
      const float full_h = stmlib::PositiveReciprocal(
          1.0f + reciprocal_q * full_g + full_g * full_g);
      const float full_r_plus_g = reciprocal_q + full_g;
      float g;
      float r_plus_g;
      float h;
      float b0;
      float a1;
      float a2;
      if (!BuildRate2Coefficients(
              full_g, full_r_plus_g, full_h,
              &g, &r_plus_g, &h, &b0, &a1, &a2)) return false;
      const float rate2_reciprocal_q = r_plus_g - g;
      if (g < minimum_tan ||
          g > FM1_MODAL_HYBRID_DIRECT_FORM_MAX_TAN ||
          rate2_reciprocal_q <
              1.02f / FM1_MODAL_HYBRID_DIRECT_FORM_MAX_Q ||
          g * rate2_reciprocal_q <
              FM1_MODAL_HYBRID_DIRECT_FORM_MIN_TAN_R ||
          !__builtin_isfinite(h)) return false;

      DirectStateTransform next_transform;
      if (!ComputeDirectStateTransform(g, r_plus_g, h, &next_transform))
        return false;
      if (direct_state_valid_[i]) {
        if (!direct_transform_valid_[i]) return false;
        const float old_x1 = direct_low_rate_[i]
            ? rate2_input_x1_ : input_x1_;
        const float old_x2 = direct_low_rate_[i]
            ? rate2_input_x2_ : input_x2_;
        float tpt_1;
        float tpt_2;
        float y1;
        float y2;
        DirectStateToTptState(
            direct_transform_[i], direct_y1_[i], direct_y2_[i],
            old_x1, old_x2, &tpt_1, &tpt_2);
        TptStateToDirectState(
            next_transform, tpt_1, tpt_2,
            rate2_input_x1_, rate2_input_x2_, &y1, &y2);
        if (!__builtin_isfinite(tpt_1) || !__builtin_isfinite(tpt_2) ||
            !__builtin_isfinite(y1) || !__builtin_isfinite(y2)) return false;
      } else {
        if (!__builtin_isfinite(state_1_[i]) ||
            !__builtin_isfinite(state_2_[i])) return false;
        float y1;
        float y2;
        TptStateToDirectState(
            next_transform, state_1_[i], state_2_[i],
            rate2_input_x1_, rate2_input_x2_, &y1, &y2);
        if (!__builtin_isfinite(y1) || !__builtin_isfinite(y2)) return false;
      }
    }
    return true;
  }

  bool CanUseRate2() const {
    for (int i = 0; i < batch_size; ++i) {
      if (!rate2_coeff_valid_[i]) return false;
      if (direct_state_valid_[i] && direct_transform_valid_[i] &&
          direct_low_rate_[i]) continue;
      const float g = rate2_g_[i];
      const float r_plus_g = rate2_r_plus_g_[i];
      const float h = rate2_h_[i];
      DirectStateTransform next_transform;
      if (!ComputeDirectStateTransform(g, r_plus_g, h, &next_transform))
        return false;
      if (direct_state_valid_[i] && !direct_transform_valid_[i]) return false;
      if (direct_state_valid_[i] && !direct_low_rate_[i]) {
        float tpt_1;
        float tpt_2;
        float y1;
        float y2;
        DirectStateToTptState(
            direct_transform_[i], direct_y1_[i], direct_y2_[i],
            input_x1_, input_x2_, &tpt_1, &tpt_2);
        TptStateToDirectState(
            next_transform, tpt_1, tpt_2,
            rate2_input_x1_, rate2_input_x2_, &y1, &y2);
        if (!__builtin_isfinite(tpt_1) || !__builtin_isfinite(tpt_2) ||
            !__builtin_isfinite(y1) || !__builtin_isfinite(y2)) return false;
      } else if (!direct_state_valid_[i]) {
        float y1;
        float y2;
        if (!__builtin_isfinite(state_1_[i]) ||
            !__builtin_isfinite(state_2_[i])) return false;
        TptStateToDirectState(
            next_transform, state_1_[i], state_2_[i],
            rate2_input_x1_, rate2_input_x2_, &y1, &y2);
        if (!__builtin_isfinite(y1) || !__builtin_isfinite(y2)) return false;
      }
    }
    return true;
  }

  void UpdateOtherInputHistory(
      bool active_low_rate, const float* other_input, size_t size) {
    if (!size) return;
    float* x1 = active_low_rate ? &input_x1_ : &rate2_input_x1_;
    float* x2 = active_low_rate ? &input_x2_ : &rate2_input_x2_;
    const float last1 = other_input[size - 1];
    const float last2 = size > 1 ? other_input[size - 2] : *x1;
    if (size > 1) {
      *x2 = last2;
      *x1 = last1;
    } else {
      *x2 = *x1;
      *x1 = last1;
    }
  }
 private:
#endif

  template<stmlib::FilterMode mode, bool add, bool capture, bool cached>
  void ProcessDirectForm(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      float* cached_g,
      float* cached_r_plus_g,
      float* cached_h,
      float* cached_gain,
      float input_last1,
      float input_last2) {
    for (int i = 0; i < batch_size; ++i) {
      float g;
      float r_plus_g;
      float h;
      float mode_gain;
      if (cached) {
        // The coefficient cache continues to hold the TPT coefficients so
        // the ordinary implementation remains a safe fallback.
        g = cached_g[i];
        r_plus_g = cached_r_plus_g[i];
        h = cached_h[i];
        mode_gain = cached_gain[i];
      } else {
#if FM1_MODAL_CUBIC_TAN_MAX_HZ > 0
        if (batch_size == kModeBatchSize &&
            f[i] < static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) /
                kSampleRate) {
          const float f2 = f[i] * f[i];
          const float f_max =
              static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) / kSampleRate;
          const float cubic = (M_PI_POW_3 / 3.0f) +
              0.88f * (2.0f * M_PI_POW_5 / 15.0f) * f_max * f_max;
          g = f[i] * (M_PI_F + f2 * cubic);
        } else {
          g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
        }
#else
        g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
#endif
        const float r = stmlib::PositiveReciprocal(q[i]);
        h = stmlib::PositiveReciprocal(1.0f + r * g + g * g);
        r_plus_g = r + g;
        mode_gain = gain[i];
      }

      if (!cached || !direct_transform_valid_[i]) {
        direct_transform_valid_[i] = ComputeDirectStateTransform(
            g, r_plus_g, h, &direct_transform_[i]);
      }

      if (!direct_transform_valid_[i]) {
        float state_1 = state_1_[i];
        float state_2 = state_2_[i];
        for (size_t j = 0; j < size; ++j) {
          const float hp = (in[j] - r_plus_g * state_1 - state_2) * h;
          const float g_hp = g * hp;
          const float bp = g_hp + state_1;
          state_1 = g_hp + bp;
          const float g_bp = g * bp;
          const float lp = g_bp + state_2;
          state_2 = g_bp + lp;
          const float contribution = mode_gain *
              ((mode == stmlib::FILTER_MODE_LOW_PASS) ? lp : bp);
          if (add || i > 0) {
            out[j] += contribution;
          } else {
            out[j] = contribution;
          }
        }
        state_1_[i] = __builtin_fabsf(state_1) < 1.0e-20f
            ? 0.0f : state_1;
        state_2_[i] = __builtin_fabsf(state_2) < 1.0e-20f
            ? 0.0f : state_2;
        direct_state_valid_[i] = false;
        if (capture) {
          cached_g[i] = g;
          cached_r_plus_g[i] = r_plus_g;
          cached_h[i] = h;
          cached_gain[i] = mode_gain;
        }
        continue;
      }

      if (!cached || !direct_state_valid_[i]) {
        TptStateToDirectState(
            direct_transform_[i], state_1_[i], state_2_[i],
            input_x1_, input_x2_, &direct_y1_[i], &direct_y2_[i]);
      }

      const float g2 = g * g;
      const float b0 = g * h;
      const float common = 2.0f * h * g * r_plus_g;
      const float doubled_g2 = 2.0f * h * g2;
      const float a1 = -2.0f + common + doubled_g2;
      const float a2 = 1.0f - common + doubled_g2;
      float y1 = direct_y1_[i];
      float y2 = direct_y2_[i];
      for (size_t j = 0; j < size; ++j) {
        const float x2 = j >= 2 ? in[j - 2]
            : (j == 1 ? input_x1_ : input_x2_);
        const float y = b0 * (in[j] - x2) - a1 * y1 - a2 * y2;
        const float contribution = mode_gain * y;
        if (add || i > 0) {
          out[j] += contribution;
        } else {
          out[j] = contribution;
        }
        y2 = y1;
        y1 = y;
      }
      y1 = __builtin_fabsf(y1) < 1.0e-20f ? 0.0f : y1;
      y2 = __builtin_fabsf(y2) < 1.0e-20f ? 0.0f : y2;
      direct_y1_[i] = y1;
      direct_y2_[i] = y2;
      DirectStateToTptState(
          direct_transform_[i], y1, y2, input_last1, input_last2,
          &state_1_[i], &state_2_[i]);
      state_1_[i] = __builtin_fabsf(state_1_[i]) < 1.0e-20f
          ? 0.0f : state_1_[i];
      state_2_[i] = __builtin_fabsf(state_2_[i]) < 1.0e-20f
          ? 0.0f : state_2_[i];
      direct_state_valid_[i] = true;
      if (capture) {
        cached_g[i] = g;
        cached_r_plus_g[i] = r_plus_g;
        cached_h[i] = h;
        cached_gain[i] = mode_gain;
      }
    }
  }
#if FM1_MODAL_DF_KERNEL_RAM
  struct DirectKernelState {
    float b0, a1, a2, gain, input_x1, input_x2, y1, y2;
  };
  template<bool append>
  static FM1_MODAL_DF_KERNEL_CODE void RenderDirectKernel(
      const float* in, float* out, size_t size, DirectKernelState* state) {
    const float b0 = state->b0, a1 = state->a1, a2 = state->a2;
    const float mode_gain = state->gain;
    const float input_x1 = state->input_x1, input_x2 = state->input_x2;
    float y1 = state->y1, y2 = state->y2;
    for (size_t j = 0; j < size; ++j) {
      const float x2 = j >= 2 ? in[j - 2]
          : (j == 1 ? input_x1 : input_x2);
      const float y = b0 * (in[j] - x2) - a1 * y1 - a2 * y2;
      const float contribution = mode_gain * y;
      if (append) out[j] += contribution;
      else out[j] = contribution;
      y2 = y1;
      y1 = y;
    }
    state->y1 = y1;
    state->y2 = y2;
  }
#endif
  struct HybridModeWork {
    float g;
    float r_plus_g;
    float h;
    float mode_gain;
    float b0;
    float a1;
    float a2;
    float y1;
    float y2;
    float tpt_state_1;
    float tpt_state_2;
    bool use_direct;
  };
#if FM1_MODAL_DF_KERNEL_RAM
  // Both loops advance two samples per iteration. A null drive means
  // free decay. Gains occupy the two float parameters of the RAM ABI.
  template<bool add>
  static FM1_MODAL_DF_KERNEL_CODE void RenderPairedDirectKernel(
      const float* drive, float* out, size_t size,
      HybridModeWork* a, HybridModeWork* b, int i,
      float gain_a, float gain_b) {
    const float b0a = a->b0, a1a = a->a1, a2a = a->a2;
    const float b0b = b->b0, a1b = b->a1, a2b = b->a2;
    float y1a = a->y1, y2a = a->y2;
    float y1b = b->y1, y2b = b->y2;
    if (!drive) {
      // Free decay on a coefficient change. Keep the accumulation order
      // and state flush threshold of the ordinary driven kernel.
      for (float* end = out + size; out != end; out += 2) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
        const float ua = -a1a * y1a - a2a * y2a;
        const float ub = -a1b * y1b - a2b * y2b;
        const float va = -a1a * ua - a2a * y1a;
        const float vb = -a1b * ub - a2b * y1b;
        out[0] += gain_a * ua;
        out[0] += gain_b * ub;
        out[1] += gain_a * va;
        out[1] += gain_b * vb;
        y1a = va; y2a = ua;
        y1b = vb; y2b = ub;
      }
    } else {
      // Keep the original rounding of both the feedback and the mix.
      const float* end = drive + size;
      for (; drive != end; drive += 2, out += 2) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
        const float ua = (-a2a * y2a - a1a * y1a) + b0a * drive[0];
        const float ub = (-a2b * y2b - a1b * y1b) + b0b * drive[0];
        const float va = (-a2a * y1a - a1a * ua) + b0a * drive[1];
        const float vb = (-a2b * y1b - a1b * ub) + b0b * drive[1];
#else
        const float ua = b0a * drive[0] - a1a * y1a - a2a * y2a;
        const float ub = b0b * drive[0] - a1b * y1b - a2b * y2b;
        const float va = b0a * drive[1] - a1a * ua - a2a * y1a;
        const float vb = b0b * drive[1] - a1b * ub - a2b * y1b;
#endif
        const float o0 = (add || i > 0) ? out[0] + gain_a * ua : gain_a * ua;
        out[0] = o0 + gain_b * ub;
        const float o1 = (add || i > 0) ? out[1] + gain_a * va : gain_a * va;
        out[1] = o1 + gain_b * vb;
        y1a = va; y2a = ua;
        y1b = vb; y2b = ub;
      }
    }
    a->y1 = y1a; a->y2 = y2a;
    b->y1 = y1b; b->y2 = y2b;
  }
#endif

  // Match the original state flush, including +0 at either sign.
  // For nonnegative IEEE float magnitudes the bit order is numeric.
  // Both operands fit in 31 bits, so the sign of (limit - 1 - abs)
  // produces an all-ones mask exactly at and above the threshold.
  static inline float FlushSmall(
      float x, float threshold = FM1_MODAL_DIRECT_DEAD_STATE) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t word, limit;
    __builtin_memcpy(&word, &x, sizeof(word));
    __builtin_memcpy(&limit, &threshold, sizeof(limit));
    uint32_t keep = limit - 1u - (word & 0x7fffffffu);
    __asm__("%0 = %0 >>> 31" : "+r"(keep) : : "cc");
    word &= keep;
    __builtin_memcpy(&x, &word, sizeof(x));
    return x;
#else
    return __builtin_fabsf(x) < threshold ? 0.0f : x;
#endif
  }

  template<bool zero_history = false>
  void RecoverTptState(int i) {
    float s1, s2;
    DirectStateToTptState<zero_history>(
        direct_transform_[i], direct_y1_[i], direct_y2_[i],
        input_x1_, input_x2_, &s1, &s2);
    state_1_[i] = FlushSmall(s1);
    state_2_[i] = FlushSmall(s2);
  }

  // The four modes share these arguments. Passing one block leaves
  // the mode, its state and the output record in argument registers.
  struct HybridParameters {
    const float* frequency;
    const float* q;
    const float* gain;
    const ModalCachedCoefficients* source;
    ModalCachedCoefficients* destination;
  };

  template<bool capture, bool cached, bool zero_history = false>
  void PrepareHybridMode(
      int i, const HybridParameters& p, HybridModeWork* __restrict work) {
    // Recover the TPT state before replacing the coefficients. Keep
    // this step separate from preparation to limit live registers.
    if (!cached && direct_state_valid_[i]) {
      RecoverTptState<zero_history>(i);
    }
    float full_g;
    float full_r_plus_g;
    float full_h;
    if (cached) {
      full_g = p.source[i].g;
      full_r_plus_g = p.source[i].r_plus_g;
      full_h = p.source[i].h;
      work->mode_gain = p.source[i].gain;
    } else {
#if FM1_MODAL_CUBIC_TAN_MAX_HZ > 0
      if (__builtin_expect(
              batch_size == kModeBatchSize &&
              p.frequency[i] < static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) /
                  kSampleRate, 1)) {
        const float f2 = p.frequency[i] * p.frequency[i];
        const float f_max =
            static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) / kSampleRate;
        const float cubic = (M_PI_POW_3 / 3.0f) +
            0.88f * (2.0f * M_PI_POW_5 / 15.0f) * f_max * f_max;
        full_g = p.frequency[i] * (M_PI_F + f2 * cubic);
      } else {
        full_g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(p.frequency[i]);
      }
#else
      full_g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(p.frequency[i]);
#endif
      const float r = stmlib::PositiveReciprocal(p.q[i]);
      full_h = stmlib::PositiveReciprocal(1.0f + r * full_g + full_g * full_g);
      full_r_plus_g = r + full_g;
      work->mode_gain = p.gain[i];
    }

    // Both paths use these coefficients even when the mode is at rest.
    if (capture) {
      p.destination[i] = {full_g, full_r_plus_g, full_h, work->mode_gain};
    }
    float g = full_g;
    float r_plus_g = full_r_plus_g;
    float h = full_h;

    const float reciprocal_q = r_plus_g - g;
    const float minimum_tan =
        1.01f * M_PI_F * FM1_MODAL_HYBRID_DIRECT_FORM_MIN_HZ / kSampleRate;
    bool use_direct =
        g >= minimum_tan &&
        g <= FM1_MODAL_HYBRID_DIRECT_FORM_MAX_TAN &&
        reciprocal_q >= 1.02f / FM1_MODAL_HYBRID_DIRECT_FORM_MAX_Q &&
        g * reciprocal_q >= FM1_MODAL_HYBRID_DIRECT_FORM_MIN_TAN_R;
    // A valid direct history always has the transform that produced it.
    const bool transform_is_current = cached && direct_state_valid_[i];
    DirectStateTransform next_transform;
    // On a cache hit the original transform can stay live until the
    // mode leaves direct form.
    if (cached && !use_direct && direct_state_valid_[i]) {
      RecoverTptState(i);
    }
    if (use_direct && !transform_is_current) {
      // For a freshly computed filter in the ordinary range,
      // 0.74 <= e <= 37, h >= 1/44 and 2*g/e^2 > 1.4e-6.
      // Keep the full transform checks for supplied coefficients.
      const bool bounded = !cached &&
          g >= 0.001f && g <= 6.0f &&
          reciprocal_q >= 0.0f && reciprocal_q <= 1.001f;
      use_direct = ComputeDirectStateTransform(
          g, r_plus_g, h, &next_transform, bounded);
    }

    if (!use_direct) {
      direct_state_valid_[i] = false;
      direct_transform_valid_[i] = false;
      work->tpt_state_1 = state_1_[i];
      work->tpt_state_2 = state_2_[i];
      work->use_direct = false;
      work->g = g;
      work->r_plus_g = r_plus_g;
      work->h = h;
    } else {
      if (!transform_is_current) {
        // Both rendering paths commit the output delays before this mode
        // is visited again. An unchanged transform already has valid delays.
        direct_transform_[i] = next_transform;
        direct_transform_valid_[i] = true;
        direct_state_valid_[i] = true;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        if (!cached) {
#pragma clang fp reassociate(off)
          const DirectStateTransform& t = direct_transform_[i];
          // Fresh coefficients and cached ones used different rounding
          // orders on the target. Preserve each across mode changes.
          if (zero_history) {
            // Preserve the signs of both zero input terms.
            const float a = __builtin_copysignf(0.0f, t.alpha());
            const float b = __builtin_copysignf(0.0f, t.beta);
            work->y1 = (t.m0 * state_1_[i] + a) + t.m1 * state_2_[i];
            work->y2 = (t.n1 * state_2_[i] + b) + t.n0 * state_1_[i] + a;
          } else {
            work->y1 = (t.m0 * state_1_[i] + t.alpha() * input_x1_) +
                t.m1 * state_2_[i];
            work->y2 = (t.n1 * state_2_[i] + t.beta * input_x1_) +
                t.n0 * state_1_[i] + t.alpha() * input_x2_;
          }
        } else
#endif
        {
          TptStateToDirectState(
              direct_transform_[i], state_1_[i], state_2_[i],
              input_x1_, input_x2_, &work->y1, &work->y2);
        }
      } else {
        work->y1 = direct_y1_[i];
        work->y2 = direct_y2_[i];
      }
      float b0;
      float a1;
      float a2;
      if (!transform_is_current) {
        const float g2 = g * g;
        b0 = g * h;
        const float common = 2.0f * h * g * r_plus_g;
        const float doubled_g2 = 2.0f * h * g2;
        a1 = -2.0f + common + doubled_g2;
        a2 = 1.0f - common + doubled_g2;
        direct_recurrence_b0_[i] = b0;
        direct_recurrence_a1_[i] = a1;
        direct_recurrence_a2_[i] = a2;
      } else {
        b0 = direct_recurrence_b0_[i];
        a1 = direct_recurrence_a1_[i];
        a2 = direct_recurrence_a2_[i];
      }
      work->b0 = b0;
      work->a1 = a1;
      work->a2 = a2;
      work->use_direct = true;
    }
  }

  void FinishHybridDirectMode(int i, float y1, float y2) {
    y1 = FlushSmall(y1);
    y2 = FlushSmall(y2);
    direct_y1_[i] = y1;
    direct_y2_[i] = y2;
  }

  static float CachedModeGain(
      const ModalCachedCoefficients* cached, int i) {
    return cached[i].gain;
  }

  static float CachedModeGain(const float* cached_gain, int i) {
    return cached_gain[i];
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static inline uint32_t Bits(float value) {
    uint32_t bits;
    __builtin_memcpy(&bits, &value, sizeof(bits));
    return bits;
  }

  bool AllDirect() const {
    // On R3 the four validity flags occupy consecutive bytes.
    static_assert(kModeBatchSize == 4 && sizeof(bool) == 1, "Modal flags");
    uint32_t valid;
    __builtin_memcpy(&valid, direct_state_valid_, sizeof(valid));
    return valid == 0x01010101u;
  }

  // Full silent batches can advance directly from the saved recurrence.
  // Both delayed inputs and the excitation are +0. Keep the paired sum
  // rounded before adding the earlier modes as in the R3 cached loop.
  __attribute__((noinline)) void RenderCachedDecay(
      const ModalCachedCoefficients* cached_gain, float* out) {
    // Both pairs have fixed state and gain offsets on a full cache hit.
#pragma clang loop unroll(full)
    for (int k = 0; k < kModeBatchSize; k += 2) {
      float a1 = direct_y1_[k], a2 = direct_y2_[k];
      float b1 = direct_y1_[k + 1], b2 = direct_y2_[k + 1];
      const uint32_t states = Bits(a1) | Bits(a2) | Bits(b1) | Bits(b2);
      if ((states & 0x7fffffffu) == 0) continue;
      const float x1 = direct_recurrence_a1_[k];
      const float x2 = -direct_recurrence_a2_[k];
      const float y1 = direct_recurrence_a1_[k + 1];
      const float y2 = -direct_recurrence_a2_[k + 1];
      const float ga = CachedModeGain(cached_gain, k);
      const float gb = CachedModeGain(cached_gain, k + 1);
#pragma clang loop unroll_count(6)
      for (size_t j = 0; j < kMaxBlockSize; ++j) {
#pragma clang fp reassociate(off)
        const float va = x2 * a2 - x1 * a1;
        const float vb = y2 * b2 - y1 * b1;
        out[j] += ga * va + gb * vb;
        a2 = a1; a1 = va;
        b2 = b1; b1 = vb;
      }
      direct_y1_[k] = FlushSmall(a1, FM1_MODAL_DIRECT_DEAD_STATE);
      direct_y2_[k] = FlushSmall(a2, FM1_MODAL_DIRECT_DEAD_STATE);
      direct_y1_[k + 1] = FlushSmall(b1, FM1_MODAL_DIRECT_DEAD_STATE);
      direct_y2_[k + 1] = FlushSmall(b2, FM1_MODAL_DIRECT_DEAD_STATE);
    }
#if defined(TEST) && FM1_MODAL_MULTIRATE_DIAGNOSTICS
    ++fm1_modal_test_persistent_direct_cache_hits;
#endif
  }
#endif

  template<stmlib::FilterMode mode, bool add, typename CachedGain>
  // Keep pair scratch out of the hybrid path when a cached mode is TPT.
  __attribute__((noinline))
  bool TryProcessCachedDirectForm(
      const CachedGain* cached_gain,
      const float* in,
      float* out,
      size_t size, bool zero_block = false,
      const float* drive = nullptr) {
    if (batch_size != kModeBatchSize || size > kMaxBlockSize) {
      return false;
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (!AllDirect()) return false;
#else
    for (int i = 0; i < kModeBatchSize; ++i) {
      if (!direct_state_valid_[i]) {
        return false;
      }
    }

#endif
    const float* process_input = in;
    /* Resonator::Process routes aliasing input through ProcessInternal's
     * existing copy path. Avoid reserving this buffer in the cache helper. */
    if (in == out) {
      return false;
    }
    const float input_last1 = size ? process_input[size - 1] : input_x1_;
    const float input_last2 = size > 1 ? process_input[size - 2] : input_x1_;

    // A silent slice still has excitation if either delayed input is nonzero.
    uint32_t prev1_bits, prev2_bits;
    __builtin_memcpy(&prev1_bits, &input_x1_, sizeof(prev1_bits));
    __builtin_memcpy(&prev2_bits, &input_x2_, sizeof(prev2_bits));
    const bool silent_input = zero_block && (prev1_bits | prev2_bits) == 0;

    for (int i = 0; i < kModeBatchSize; i += 2) {
      const float gain_a = CachedModeGain(cached_gain, i);
      const float gain_b = CachedModeGain(cached_gain, i + 1);
      const float b0a = direct_recurrence_b0_[i];
      const float a1a = direct_recurrence_a1_[i];
      const float a2a = direct_recurrence_a2_[i];
      const float b0b = direct_recurrence_b0_[i + 1];
      const float a1b = direct_recurrence_a1_[i + 1];
      const float a2b = direct_recurrence_a2_[i + 1];
      float y1a = direct_y1_[i];
      float y2a = direct_y2_[i];
      float y1b = direct_y1_[i + 1];
      float y2b = direct_y2_[i + 1];
      if (silent_input) {
        // Silent excitation: both modes decay freely, y = -a1*y1 - a2*y2. The
        // zero drive term is dropped (it only ever contributed a signed zero).
        if (y1a == 0.0f && y2a == 0.0f && y1b == 0.0f && y2b == 0.0f) {
          // Both modes are dead: every contribution is zero.
          if (!(add || i > 0)) {
            for (size_t j = 0; j < size; ++j) out[j] = 0.0f;
          }
          continue;
        }
        const float na1a = -a1a, na2a = -a2a, na1b = -a1b, na2b = -a2b;
        float* po = out;
        float* const po_end = out + (size & ~static_cast<size_t>(1));
        // Two samples per iteration: the delay line rotates without moves.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
        for (; po != po_end; po += 2) {
          const float ya0 = na1a * y1a + na2a * y2a;
          const float ya1 = na1a * ya0 + na2a * y1a;
          const float yb0 = na1b * y1b + na2b * y2b;
          const float yb1 = na1b * yb0 + na2b * y1b;
          float o0 = (add || i > 0) ? po[0] + gain_a * ya0 : gain_a * ya0;
          float o1 = (add || i > 0) ? po[1] + gain_a * ya1
                                    : gain_a * ya1;
          o0 += gain_b * yb0;
          o1 += gain_b * yb1;
          po[0] = o0;
          po[1] = o1;
          y2a = ya0; y1a = ya1;
          y2b = yb0; y1b = yb1;
        }
        if (size & 1) {
          float* const pl = po;
          const float ya = na1a * y1a + na2a * y2a;
          const float yb = na1b * y1b + na2b * y2b;
          float o = (add || i > 0) ? pl[0] + gain_a * ya : gain_a * ya;
          o += gain_b * yb;
          pl[0] = o;
          y2a = y1a; y1a = ya;
          y2b = y1b; y1b = yb;
        }
#if FM1_MODAL_DF_KERNEL_RAM
      } else if (drive) {
        HybridModeWork a, b;
        a.b0 = b0a; a.a1 = a1a; a.a2 = a2a;
        b.b0 = b0b; b.a1 = a1b; b.a2 = a2b;
        a.y1 = y1a; a.y2 = y2a;
        b.y1 = y1b; b.y2 = y2b;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        if (add && size == kMaxBlockSize) {
          a.mode_gain = gain_a;
          b.mode_gain = gain_b;
          RenderFullDriven(a, b, drive, out);
        } else
#endif
        {
          auto volatile kernel = &RenderPairedDirectKernel<add>;
          kernel(drive, out, size, &a, &b, i, gain_a, gain_b);
        }
        y1a = a.y1; y2a = a.y2;
        y1b = b.y1; y2b = b.y2;
#endif
      } else {
        float input_history_1 = input_x1_;
        float input_history_2 = input_x2_;
        for (size_t j = 0; j < size; ++j) {
          const float x = process_input[j];
          const float x2 = input_history_2;
          const float ya = b0a * (x - x2) - a1a * y1a - a2a * y2a;
          const float contribution_a = gain_a * ya;
          if (add || i > 0) out[j] += contribution_a;
          else out[j] = contribution_a;
          const float yb = b0b * (x - x2) - a1b * y1b - a2b * y2b;
          out[j] += gain_b * yb;
          y2a = y1a;
          y1a = ya;
          y2b = y1b;
          y1b = yb;
          input_history_2 = input_history_1;
          input_history_1 = x;
        }
      }
      y1a = FlushSmall(y1a, FM1_MODAL_DIRECT_DEAD_STATE);
      y2a = FlushSmall(y2a, FM1_MODAL_DIRECT_DEAD_STATE);
      y1b = FlushSmall(y1b, FM1_MODAL_DIRECT_DEAD_STATE);
      y2b = FlushSmall(y2b, FM1_MODAL_DIRECT_DEAD_STATE);
      direct_y1_[i] = y1a;
      direct_y2_[i] = y2a;
      direct_y1_[i + 1] = y1b;
      direct_y2_[i + 1] = y2b;
    }
    if (size > 1) {
      input_x2_ = input_last2;
      input_x1_ = input_last1;
    } else if (size == 1) {
      input_x2_ = input_x1_;
      input_x1_ = input_last1;
    }
#if defined(TEST) && FM1_MODAL_MULTIRATE_DIAGNOSTICS
    ++fm1_modal_test_persistent_direct_cache_hits;
#endif
    return true;
  }

  static inline bool AtRest(
      float a, float b, float c = 0.0f, float d = 0.0f) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // All four magnitudes vanish exactly when their bitwise OR has
    // no bits left after shifting out the shared sign bit.
    return ((Bits(a) | Bits(b) | Bits(c) | Bits(d)) << 1) == 0u;
#else
    return a == 0.0f && b == 0.0f && c == 0.0f && d == 0.0f;
#endif
  }

  template<stmlib::FilterMode mode, bool add>
  void RenderHybridScalarMode(
      int i, const float* in, float* out, size_t size,
      HybridModeWork* __restrict work, bool silent_input, const float* drive) {
    if (__builtin_expect(!work->use_direct, 1)) {
      float state_1 = work->tpt_state_1;
      float state_2 = work->tpt_state_2;
      // Only skip an additive contribution. A replacing mode must
      // still clear the destination when its contribution is zero.
      if ((add || i > 0) && silent_input && AtRest(state_1, state_2)) {
        state_1_[i] = state_2_[i] = 0.0f;
        return;
      }
      // Specialize the same recurrence for free decay. Keep all
      // integrator steps, even when excitation samples are zero.
      const auto step = [&](size_t j, bool silent) __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Keep the original scalar rounding when hoisting coefficients.
#pragma clang fp reassociate(off)
#endif
        const float x = silent ? 0.0f : in[j];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        const float feedback = work->r_plus_g * state_1 + state_2;
        float hp;
        if (silent) {
          // On R3 the zero-input subtraction flips the feedback sign.
          // Move that sign to the fixed multiplier for the whole decay.
          float negative_h = -work->h;
          __asm__("" : "+r"(negative_h));
          hp = negative_h * feedback;
        } else {
          hp = (x - feedback) * work->h;
        }
#else
        const float hp =
            (x - work->r_plus_g * state_1 - state_2) * work->h;
#endif
        const float g_hp = work->g * hp;
        const float bp = g_hp + state_1;
        state_1 = g_hp + bp;
        const float g_bp = work->g * bp;
        const float lp = g_bp + state_2;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        state_2 += (work->g * 2.0f) * bp;
#else
        state_2 = g_bp + lp;
#endif
        const float contribution = work->mode_gain *
            ((mode == stmlib::FILTER_MODE_LOW_PASS) ? lp : bp);
        if (add || i > 0) out[j] += contribution;
        else out[j] = contribution;
      };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      const uintptr_t src = reinterpret_cast<uintptr_t>(in);
      const uintptr_t dst = reinterpret_cast<uintptr_t>(out);
      const uintptr_t gap = src < dst ? dst - src : src - dst;
      if (size == kMaxBlockSize && !silent_input) {
#pragma clang loop unroll(full)
        for (size_t j = 0; j < kMaxBlockSize; ++j) step(j, false);
      } else if (size == kMaxBlockSize && gap >= kMaxBlockSize * sizeof(float) &&
          silent_input && (add || i > 0) &&
          mode == stmlib::FILTER_MODE_BAND_PASS) {
#pragma clang loop unroll_count(12)
        for (size_t j = 0; j < kMaxBlockSize; ++j) step(j, true);
      } else
#endif
      {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
        for (size_t j = 0; j < size; ++j) step(j, false);
      }
      state_1_[i] = FlushSmall(state_1);
      state_2_[i] = FlushSmall(state_2);
      return;
    }

    float y1 = work->y1;
    float y2 = work->y2;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // A mixed pair has one direct mode. Share the two-sample difference
    // with the other direct modes, keeping the scalar feedback rounding.
    if (add && size == kMaxBlockSize && (silent_input || drive)) {
      const auto sample = [&](size_t j, float input)
          __attribute__((always_inline)) {
#pragma clang fp reassociate(off)
        const float y = input - (work->a1 * y1 + work->a2 * y2);
        out[j] += work->mode_gain * y;
        y2 = y1;
        y1 = y;
      };
      if (silent_input) {
#pragma clang loop unroll_count(2)
        for (size_t j = 0; j < kMaxBlockSize; ++j) sample(j, 0.0f);
      } else {
#pragma clang loop unroll_count(2)
        for (size_t j = 0; j < kMaxBlockSize; ++j) {
          sample(j, work->b0 * drive[j]);
        }
      }
      FinishHybridDirectMode(i, y1, y2);
      return;
    }
#endif
    for (size_t j = 0; j < size; ++j) {
      const float x2 = j >= 2 ? in[j - 2]
          : (j == 1 ? input_x1_ : input_x2_);
      const float y = work->b0 * (in[j] - x2) -
          work->a1 * y1 - work->a2 * y2;
      const float contribution = work->mode_gain * y;
      if (add || i > 0) out[j] += contribution;
      else out[j] = contribution;
      y2 = y1;
      y1 = y;
    }
    FinishHybridDirectMode(i, y1, y2);
  }

  template<bool add>
  __attribute__((noinline)) void RenderUnsharedPair(
      const float* in, float* out, size_t size, HybridModeWork& a,
      HybridModeWork& b, int i) {
    const float b0a = a.b0, a1a = a.a1, a2a = a.a2;
    const float gain_a = a.mode_gain;
    const float b0b = b.b0, a1b = b.a1, a2b = b.a2;
    const float gain_b = b.mode_gain;
    float y1a = a.y1, y2a = a.y2;
    float y1b = b.y1, y2b = b.y2;
    // Advance a pointer so an overlapping output remains observable
    // when the delayed input is read.
    const float* prev1 = &input_x1_;
    float x2 = input_x2_;
    for (size_t j = 0; j < size; ++j) {
      const float x = in[j];
      const float ya = b0a * (x - x2) - a1a * y1a - a2a * y2a;
      const float contribution_a = gain_a * ya;
      if (add || i > 0) out[j] += contribution_a;
      else out[j] = contribution_a;
      const float yb = b0b * (x - x2) - a1b * y1b - a2b * y2b;
      const float contribution_b = gain_b * yb;
      out[j] += contribution_b;
      x2 = *prev1;
      prev1 = &in[j];
      y2a = y1a; y1a = ya;
      y2b = y1b; y1b = yb;
    }
    a.y1 = y1a; a.y2 = y2a;
    b.y1 = y1b; b.y2 = y2b;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Fixed-size additive pairs can run without the general RAM kernel's
  // loop and dispatch overhead. Keep its separate feedback and mix order
  // for driven pairs and free decay. Short blocks still use that kernel.
  static __attribute__((noinline)) void RenderFullDecay(
      HybridModeWork& __restrict a, HybridModeWork& __restrict b,
      float* __restrict out) {
    const float x1 = -a.a1, x2 = a.a2;
    const float y1 = -b.a1, y2 = b.a2;
    float a1 = a.y1, a2 = a.y2;
    float b1 = b.y1, b2 = b.y2;
    const float ga = a.mode_gain, gb = b.mode_gain;
#pragma clang loop unroll_count(12)
    for (size_t j = 0; j < kMaxBlockSize; ++j) {
#pragma clang fp reassociate(off)
      const float u = x1 * a1 - x2 * a2;
      const float v = y1 * b1 - y2 * b2;
      out[j] += ga * u;
      out[j] += gb * v;
      a2 = a1; a1 = u;
      b2 = b1; b1 = v;
    }
    a.y1 = a1; a.y2 = a2;
    b.y1 = b1; b.y2 = b2;
  }

  static __attribute__((noinline)) void RenderFullDriven(
      HybridModeWork& __restrict a, HybridModeWork& __restrict b,
      const float* __restrict drive, float* __restrict out) {
    const float x1 = a.a1, x2 = -a.a2, x0 = a.b0;
    const float y1 = b.a1, y2 = -b.a2, y0 = b.b0;
    float a1 = a.y1, a2 = a.y2;
    float b1 = b.y1, b2 = b.y2;
    const float ga = a.mode_gain, gb = b.mode_gain;
#pragma clang loop unroll(full)
    for (size_t j = 0; j < kMaxBlockSize; ++j) {
#pragma clang fp reassociate(off)
      const float u = (x2 * a2 - x1 * a1) + x0 * drive[j];
      const float v = (y2 * b2 - y1 * b1) + y0 * drive[j];
      out[j] += ga * u;
      out[j] += gb * v;
      a2 = a1; a1 = u;
      b2 = b1; b1 = v;
    }
    a.y1 = a1; a.y2 = a2;
    b.y1 = b1; b.y2 = b2;
  }

  // A full block with shared drive or free decay has the same excitation
  // and input history across all batches. Keep both decisions outside
  // the per-batch setup, leaving pair order and scalar fallback intact.
  static __attribute__((always_inline)) inline void RenderFreshBatches(
      ResonatorSvf* group, int count, const float* f, const float* q,
      const float* amplitude, ModalCachedCoefficients* dst,
      const float* in, float* out, const float* drive, bool zero_history) {
    static_assert(batch_size % 2 == 0, "Full-block modes are processed in pairs");
    // Keep only the current batch of gains on the stack.
    float mode_a[batch_size];
    HybridParameters p = {f, q, mode_a, nullptr, dst};
    const float last1 = in[kMaxBlockSize - 1];
    const float last2 = in[kMaxBlockSize - 2];
    for (int k = 0; k < count; ++k) {
      ResonatorSvf& filter = group[k];
      for (int j = 0; j < batch_size; ++j) {
        mode_a[j] = amplitude[j] * (1.0f - p.frequency[j] * 2.0f);
      }
      for (int i = 0; i < batch_size; i += 2) {
        HybridModeWork a, b;
        if (__builtin_expect(zero_history, 1)) {
          filter.PrepareHybridMode<true, false, true>(i, p, &a);
          filter.PrepareHybridMode<true, false, true>(i + 1, p, &b);
        } else {
          filter.PrepareHybridMode<true, false>(i, p, &a);
          filter.PrepareHybridMode<true, false>(i + 1, p, &b);
        }
        if (__builtin_expect(a.use_direct && b.use_direct, 1)) {
          if (drive) {
            RenderFullDriven(a, b, drive, out);
          } else if (!AtRest(a.y1, a.y2, b.y1, b.y2)) {
            RenderFullDecay(a, b, out);
          }
          filter.FinishHybridDirectMode(i, a.y1, a.y2);
          filter.FinishHybridDirectMode(i + 1, b.y1, b.y2);
        } else {
          filter.RenderHybridScalarMode<stmlib::FILTER_MODE_BAND_PASS, true>(
              i, in, out, kMaxBlockSize, &a, !drive, drive);
          filter.RenderHybridScalarMode<stmlib::FILTER_MODE_BAND_PASS, true>(
              i + 1, in, out, kMaxBlockSize, &b, !drive, drive);
        }
      }
      filter.input_x1_ = last1;
      filter.input_x2_ = last2;
      p.frequency += batch_size;
      p.q += batch_size;
      amplitude += batch_size;
      p.destination += batch_size;
    }
  }
#endif

  // Share the render loop between cache hits and misses. A hit supplies
  // a source, a miss supplies a destination, and uncached calls supply neither.
  template<stmlib::FilterMode mode, bool add, bool use_cache>
  void ProcessHybridDirectFormPaired(
      const float* f, const float* q, const float* gain,
      const float* in, float* out, size_t size,
      const ModalCachedCoefficients* source,
      ModalCachedCoefficients* destination, bool zero_block,
      const float* drive = nullptr) {
    // Keep both input delays unchanged until every mode has read them.
    // The scalar and unshared loops read the same delays directly.
    const HybridParameters parameters = {f, q, gain, source, destination};
    const float input_prev1 = input_x1_;
    const float input_prev2 = input_x2_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    float input_last1, input_last2;
    if (__builtin_expect(size > 1, 1)) {
      input_last1 = in[size - 1];
      input_last2 = in[size - 2];
    } else {
      input_last1 = size ? in[0] : input_prev1;
      input_last2 = input_prev1;
    }
    // Every mode shares the two delayed input samples. A fresh set of
    // coefficients can skip the input terms in both state conversions
    // if these samples are +0, even when the current block is driven.
    uint32_t x1, x2;
    __builtin_memcpy(&x1, &input_prev1, sizeof(x1));
    __builtin_memcpy(&x2, &input_prev2, sizeof(x2));
    const bool zero_history = (x1 | x2) == 0;
#else
    const float input_last1 = size ? in[size - 1] : input_prev1;
    const float input_last2 = size > 1 ? in[size - 2] : input_prev1;
#endif
    // Silence accepts both signs of zero, unlike the conversion above.
    const bool silent_input = zero_block && AtRest(input_prev1, input_prev2);
    for (int i = 0; i < batch_size; i += 2) {
      HybridModeWork a;
      HybridModeWork b;
      const bool has_b = i + 1 < batch_size;
      if (__builtin_expect(use_cache && source, 0)) {
        PrepareHybridMode<false, true>(i, parameters, &a);
        if (has_b) PrepareHybridMode<false, true>(i + 1, parameters, &b);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      } else if (__builtin_expect(zero_history, 1)) {
        PrepareHybridMode<use_cache, false, true>(i, parameters, &a);
        if (has_b) PrepareHybridMode<use_cache, false, true>(i + 1, parameters, &b);
#endif
      } else {
        PrepareHybridMode<use_cache, false>(i, parameters, &a);
        if (has_b) PrepareHybridMode<use_cache, false>(i + 1, parameters, &b);
      }
      if (has_b && a.use_direct && b.use_direct) {
#if FM1_MODAL_DF_KERNEL_RAM
        const bool decay = silent_input && (add || i > 0) && !(size & 1);
        if (drive || decay) {
          // With zero excitation and both delayed inputs zero, only the
          // feedback terms remain. A pair at rest can also skip the RAM
          // kernel. Finish both states even when the kernel did no work.
          if (!decay || !AtRest(a.y1, a.y2, b.y1, b.y2)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
            if (decay && size == kMaxBlockSize) {
              RenderFullDecay(a, b, out);
            } else if (add && size == kMaxBlockSize) {
              RenderFullDriven(a, b, drive, out);
            } else
#endif
            {
              auto volatile kernel = &RenderPairedDirectKernel<add>;
              kernel(decay ? nullptr : drive, out, size, &a, &b, i,
                     a.mode_gain, b.mode_gain);
            }
          }
        } else
#endif
        {
          RenderUnsharedPair<add>(in, out, size, a, b, i);
        }
        FinishHybridDirectMode(i, a.y1, a.y2);
        FinishHybridDirectMode(i + 1, b.y1, b.y2);
      } else {
        RenderHybridScalarMode<mode, add>(
            i, in, out, size, &a, silent_input, drive);
        if (has_b) {
          RenderHybridScalarMode<mode, add>(
              i + 1, in, out, size, &b, silent_input, drive);
        }
      }
    }
    if (size) {
      input_x2_ = input_last2;
      input_x1_ = input_last1;
    }
  }

  template<stmlib::FilterMode mode, bool add, bool capture, bool cached>
  void ProcessModeFirst(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      float* cached_g,
      float* cached_r_plus_g,
      float* cached_h,
      float* cached_gain) {

    for (int i = 0; i < batch_size; ++i) {
      float g;
      float r_plus_g;
      float h;
      float mode_gain;
      if (cached) {
        g = cached_g[i];
        r_plus_g = cached_r_plus_g[i];
        h = cached_h[i];
        mode_gain = cached_gain[i];
      } else {
#if FM1_MODAL_CUBIC_TAN_MAX_HZ > 0
        if (batch_size == kModeBatchSize &&
            f[i] < static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) /
                kSampleRate) {
          const float f2 = f[i] * f[i];
          const float f_max =
              static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) / kSampleRate;
          const float cubic = (M_PI_POW_3 / 3.0f) +
              0.88f * (2.0f * M_PI_POW_5 / 15.0f) * f_max * f_max;
          g = f[i] * (M_PI_F + f2 * cubic);
        } else {
          g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
        }
#else
        g = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
#endif
        const float r = stmlib::PositiveReciprocal(q[i]);
        h = stmlib::PositiveReciprocal(1.0f + r * g + g * g);
        r_plus_g = r + g;
        mode_gain = gain[i];
        if (capture) {
          cached_g[i] = g;
          cached_r_plus_g[i] = r_plus_g;
          cached_h[i] = h;
          cached_gain[i] = mode_gain;
        }
      }

      float state_1 = state_1_[i];
      float state_2 = state_2_[i];
      for (size_t j = 0; j < size; ++j) {
        const float hp = (in[j] - r_plus_g * state_1 - state_2) * h;
        const float g_hp = g * hp;
        const float bp = g_hp + state_1;
        state_1 = g_hp + bp;
        const float g_bp = g * bp;
        const float lp = g_bp + state_2;
        state_2 = g_bp + lp;
        const float contribution = mode_gain *
            ((mode == stmlib::FILTER_MODE_LOW_PASS) ? lp : bp);
        if (add || i > 0) {
          out[j] += contribution;
        } else {
          out[j] = contribution;
        }
      }
      state_1_[i] = __builtin_fabsf(state_1) < 1.0e-20f
          ? 0.0f : state_1;
      state_2_[i] = __builtin_fabsf(state_2) < 1.0e-20f
          ? 0.0f : state_2;
    }

  }

  template<stmlib::FilterMode mode, bool add>
  void ProcessModeFirstPacked(
      const ModalCachedCoefficients* cached,
      const float* in,
      float* out,
      size_t size) {

    for (int i = 0; i < batch_size; ++i) {
      const float g = cached[i].g;
      const float r_plus_g = cached[i].r_plus_g;
      const float h = cached[i].h;
      const float mode_gain = cached[i].gain;
      float state_1 = state_1_[i];
      float state_2 = state_2_[i];
      for (size_t j = 0; j < size; ++j) {
        const float hp = (in[j] - r_plus_g * state_1 - state_2) * h;
        const float g_hp = g * hp;
        const float bp = g_hp + state_1;
        state_1 = g_hp + bp;
        const float g_bp = g * bp;
        const float lp = g_bp + state_2;
        state_2 = g_bp + lp;
        const float contribution = mode_gain *
            ((mode == stmlib::FILTER_MODE_LOW_PASS) ? lp : bp);
        if (add || i > 0) {
          out[j] += contribution;
        } else {
          out[j] = contribution;
        }
      }
      state_1_[i] = __builtin_fabsf(state_1) < 1.0e-20f
          ? 0.0f : state_1;
      state_2_[i] = __builtin_fabsf(state_2) < 1.0e-20f
          ? 0.0f : state_2;
    }

  }

  template<stmlib::FilterMode mode, bool add, bool capture, bool cached>
  void ProcessInternal(
      const float* f,
      const float* q,
      const float* gain,
      const float* in,
      float* out,
      size_t size,
      float* cached_g,
      float* cached_r_plus_g,
      float* cached_h,
      float* cached_gain, bool zero_block = false) {
    const float* process_input = in;
    float input_copy[kMaxBlockSize];
    // The exciter has only one mode. It consumes each input once and
    // saves both trailing inputs before writing any samples.
    if (batch_size != 1 && in == out && size <= kMaxBlockSize) {
      for (size_t i = 0; i < size; ++i) {
        input_copy[i] = in[i];
      }
      process_input = input_copy;
    }
    const float input_prev1 = input_x1_;
    const float input_last1 = size ? process_input[size - 1] : input_prev1;
    const float input_last2 = size > 1 ? process_input[size - 2] : input_prev1;
    if (mode == stmlib::FILTER_MODE_BAND_PASS &&
        batch_size == kModeBatchSize && size <= kMaxBlockSize) {
      // Adapt the separate-array API and the in-place input copy.
      ModalCachedCoefficients coefficients[batch_size];
      if (cached) {
        for (int i = 0; i < batch_size; ++i) {
          coefficients[i] =
              {cached_g[i], cached_r_plus_g[i], cached_h[i], cached_gain[i]};
        }
      }
      ProcessHybridDirectFormPaired<mode, add, capture || cached>(
          f, q, gain, process_input, out, size,
          cached ? coefficients : nullptr, capture ? coefficients : nullptr,
          zero_block);
      if (capture) {
        for (int i = 0; i < batch_size; ++i) {
          cached_g[i] = coefficients[i].g;
          cached_r_plus_g[i] = coefficients[i].r_plus_g;
          cached_h[i] = coefficients[i].h;
          cached_gain[i] = coefficients[i].gain;
        }
      }
      return;
    }
    for (int i = 0; i < batch_size; ++i) {
      direct_state_valid_[i] = false;
      direct_transform_valid_[i] = false;
    }
    if (batch_size == kModeBatchSize && size <= kMaxBlockSize &&
        (!1 || in != out)) {
      ProcessModeFirst<mode, add, capture, cached>(
          f, q, gain, in, out, size,
          cached_g, cached_r_plus_g, cached_h, cached_gain);
      if (size > 1) {
        input_x2_ = input_last2;
        input_x1_ = input_last1;
      } else if (size == 1) {
        input_x2_ = input_x1_;
        input_x1_ = input_last1;
      }
      return;
    }
    float g[batch_size];
    float r[batch_size];
    float r_plus_g[batch_size];
    float h[batch_size];
    float state_1[batch_size];
    float state_2[batch_size];
    float gains[batch_size];
    for (int i = 0; i < batch_size; ++i) {
      if (cached) {
        g[i] = cached_g[i];
        r_plus_g[i] = cached_r_plus_g[i];
        h[i] = cached_h[i];
        gains[i] = cached_gain[i];
      } else {
#if FM1_MODAL_CUBIC_TAN_MAX_HZ > 0
        if (batch_size == kModeBatchSize &&
            f[i] < static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) /
                kSampleRate) {
          const float f2 = f[i] * f[i];
          const float f_max =
              static_cast<float>(FM1_MODAL_CUBIC_TAN_MAX_HZ) / kSampleRate;
          const float cubic = (M_PI_POW_3 / 3.0f) +
              0.88f * (2.0f * M_PI_POW_5 / 15.0f) * f_max * f_max;
          g[i] = f[i] * (M_PI_F + f2 * cubic);
        } else {
          g[i] = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
        }
#else
        g[i] = stmlib::OnePole::tan<stmlib::FREQUENCY_FAST>(f[i]);
#endif
        r[i] = stmlib::PositiveReciprocal(q[i]);
        h[i] = stmlib::PositiveReciprocal(
            1.0f + r[i] * g[i] + g[i] * g[i]);
        r_plus_g[i] = r[i] + g[i];
        gains[i] = gain[i];
        if (capture) {
          cached_g[i] = g[i];
          cached_r_plus_g[i] = r_plus_g[i];
          cached_h[i] = h[i];
          cached_gain[i] = gains[i];
        }
      }
      state_1[i] = state_1_[i];
      state_2[i] = state_2_[i];
    }
    while (size--) {
      float s_in = *in++;
      float s_out = 0.0f;
      for (int i = 0; i < batch_size; ++i) {
        const float hp = (s_in - r_plus_g[i] * state_1[i] - state_2[i]) * h[i];
        const float g_hp = g[i] * hp;
        const float bp = g_hp + state_1[i];
        state_1[i] = g_hp + bp;
        const float g_bp = g[i] * bp;
        const float lp = g_bp + state_2[i];
        state_2[i] = g_bp + lp;
        s_out += gains[i] * ((mode == stmlib::FILTER_MODE_LOW_PASS) ? lp : bp);
      }
      if (add) {
        *out++ += s_out;
      } else {
        *out++ = s_out;
      }
    }
    for (int i = 0; i < batch_size; ++i) {
      const float dead = batch_size == 1
          ? FM1_MODAL_EXCITER_DEAD_STATE : FM1_MODAL_DIRECT_DEAD_STATE;
      state_1_[i] = __builtin_fabsf(state_1[i]) < dead ? 0.0f : state_1[i];
      state_2_[i] = __builtin_fabsf(state_2[i]) < dead ? 0.0f : state_2[i];
    }
    if (size > 1) {
      input_x2_ = input_last2;
      input_x1_ = input_last1;
    } else if (size == 1) {
      input_x2_ = input_x1_;
      input_x1_ = input_last1;
    }
  }

  float state_1_[batch_size];
  float state_2_[batch_size];
  float input_x1_;
  float input_x2_;
  float direct_y1_[batch_size];
  float direct_y2_[batch_size];
  DirectStateTransform direct_transform_[batch_size];
  bool direct_state_valid_[batch_size];
  bool direct_transform_valid_[batch_size];
  float direct_recurrence_b0_[batch_size];
  float direct_recurrence_a1_[batch_size];
  float direct_recurrence_a2_[batch_size];
  
  DISALLOW_COPY_AND_ASSIGN(ResonatorSvf);
};

class Resonator {
 public:
  Resonator() { }
  ~Resonator() { }
  
  void Init(float position, int resolution);
  void Process(
      float f0,
      float structure,
      float brightness,
      float damping,
      const float* in,
      float* out,
      size_t size);
  
 private:
  int resolution_;
  
  float mode_amplitude_[kMaxNumModes];
  ResonatorSvf<kModeBatchSize> mode_filters_[kMaxNumModes / kModeBatchSize];

  bool coefficient_cache_valid_;
  // A bounded hit can certify a second structure value while leaving
  // the coefficient source and tolerance checks anchored to the first.
  uint32_t verified_structure_;
  float coefficient_source_[4];
  ModalCachedCoefficients coefficient_cache_[kMaxNumModes];
  static_assert(sizeof(coefficient_cache_) ==
                    4 * sizeof(float) * kMaxNumModes,
                "AoS modal cache must preserve the existing storage size");


  float coefficient_mode_f_[kMaxNumModes];
  float coefficient_mode_q_[kMaxNumModes];

  
  DISALLOW_COPY_AND_ASSIGN(Resonator);
};

}  // namespace plaits

#endif  // PLAITS_DSP_PHYSICAL_MODELLING_RESONATOR_H_
