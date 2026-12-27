// Copyright 2021 Emilie Gillet.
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
// Virtual analog with VCF.

// Keep the VCF's DSP helpers inline in this translation unit.
#ifndef FM1_PLAITS_VCF_RENDER_RAM
#define FM1_PLAITS_VCF_RENDER_RAM 1
#endif
#if FM1_PLAITS_VCF_RENDER_RAM
#define FM1_PLAITS_VCF_TU 1
#endif

#include "plaits/dsp/engine2/virtual_analog_vcf_engine.h"

#include <algorithm>

#include "stmlib/dsp/parameter_interpolator.h"

#undef FM1_PLAITS_VCF_TU


using namespace std;

namespace plaits {

using namespace std;
using namespace stmlib;

static __attribute__((always_inline)) inline float VcfReciprocal(float x) {
  return 1.0f / x;
}

/* stmlib::SoftClip without branches. SoftLimit(+-3) is exactly +-1 in float
 * (3 * 36 and 27 + 9 * 9 are both 108), so clamping the argument first gives
 * the same values as the two range tests. */
static __attribute__((always_inline)) inline float VcfSoftClip(float x) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Signed minimum bounds positives. Unsigned minimum with the
  // negative limit bounds negatives without changing the sign of zero.
  __asm__("%0 = smin(%1, %2)" : "=r"(x) : "r"(x), "r"(3.0f));
  __asm__("%0 = umin(%1, %2)" : "=r"(x) : "r"(x), "r"(-3.0f));
#else
  x = __builtin_fminf(__builtin_fmaxf(x, -3.0f), 3.0f);
#endif
  return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogVCFEngine::Init(BufferAllocator* allocator) {
  steady = true;
  oscillator_.Init();
  sub_oscillator_.Init();
  
  for (int i = 0; i < 2; ++i) {
    stage_[i].state_1 = stage_[i].state_2 = 0.0f;
  }
  
  previous_sub_gain_ = 0.0f;
  previous_cutoff_ = 0.0f;
  previous_stage2_gain_ = 0.0f;
  previous_q_ = 0.0f;
  previous_gain_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void VirtualAnalogVCFEngine::Reset() {
  
}

// Coefficients of both filter stages, which share one cutoff.
static __attribute__((always_inline)) inline void SetCoefficients(
    float cutoff, float q, VirtualAnalogVCFEngine::Coefficients* c) {
  const float g = OnePole::tan<FREQUENCY_FAST>(FiniteMin(cutoff, 0.25f));
  const float r0 = VcfReciprocal(0.5f + q);
  const float r1 = VcfReciprocal(0.5f + 0.025f * q);
  c->g = g;
  c->r0 = r0;
  c->h0 = VcfReciprocal(1.0f + r0 * g + g * g);
  c->r1 = r1;
  c->h1 = VcfReciprocal(1.0f + r1 * g + g * g);
}

// The input arrives in out, scaled by the input gain. Only the integrator
// states persist.
__attribute__((always_inline)) inline void VirtualAnalogVCFEngine::Filter(
    const Coefficients& c, float* out, float* aux, size_t size) {
  const float g = c.g, r0 = c.r0, h0 = c.h0, r1 = c.r1, h1 = c.h1;
  const float gain = c.gain, stage2_gain = c.stage2_gain;
  float s0_1 = stage_[0].state_1, s0_2 = stage_[0].state_2;
  float s1_1 = stage_[1].state_1, s1_2 = stage_[1].state_2;
  float* const end = out + size;
  do {
#if defined(__clang__)
    // Each subtraction and the high-pass term round before feedback.
#pragma clang fp reassociate(off)
#endif
    const float hp = (VcfSoftClip(*out) - r0 * s0_1 - g * s0_1 - s0_2) * h0;
    const float step_0 = g * hp;
    const float bp = step_0 + s0_1;
    s0_1 = step_0 + bp;
    const float step_1 = g * bp;
    float lp = step_1 + s0_2;
    s0_2 = step_1 + lp;

    lp = VcfSoftClip(lp * gain);
    const float hp1 = (lp - r1 * s1_1 - g * s1_1 - s1_2) * h1;
    const float step_2 = g * hp1;
    const float bp1 = step_2 + s1_1;
    s1_1 = step_2 + bp1;
    const float step_3 = g * bp1;
    const float lp1 = step_3 + s1_2;
    s1_2 = step_3 + lp1;
    lp += stage2_gain * (VcfSoftClip(lp1) - lp);

    *out++ = lp;
    *aux++ = VcfSoftClip(hp * gain);
  } while (out != end);
  stage_[0].state_1 = s0_1; stage_[0].state_2 = s0_2;
  stage_[1].state_1 = s1_1; stage_[1].state_2 = s1_2;
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Same operations as Filter. Keep all four integrators live. The
// input clip, AUX clip and both low-pass clips use the same rational
// function. Read coefficients and store AUX beside that arithmetic.
//
// Load a new sample only at the start of each iteration. Apply both
// input limits after mixing the main oscillator and sub. Preload the
// next filter coefficients beside the arithmetic on the last output.
#define PLAITS_VCF_CLIP(v, load, next) \
      "%[z] = " v " * " v " (f) #\n%[t] = [%[k]+28]\n" \
      "%[z] = %[z] + %[base] (f)" load "\n" \
      "%[t] = " v " * %[t] (f)\n" \
      "%[z] = " v " * %[z] (f)\n" \
      "%[t] = %[t] * " v " (f)\n" \
      "%[t] = %[t] + %[base] (f)\n" \
      v " = %[z] / %[t] (f)" next "\n"
#define PLAITS_VCF_LIMIT(v, store) \
      v " = smin(" v ", %[plus])" store "\n" \
      v " = umin(" v ", %[minus])\n"
#define PLAITS_VCF_LOAD(I, W) \
      W " = %[t] * %[a] (f) #\n" I " = [%[out]+0]\n"
#define PLAITS_VCF_FRAME(I, W, G, R, END) \
      PLAITS_VCF_STAGES(I, W) \
      PLAITS_VCF_LIMIT(I, "") \
      PLAITS_VCF_CLIP(I, "", " #\n%[z] = [%[k]+24]") \
      I " = " I " - %[y] (f) #\n%[t] = [%[k]+" G "]\n" \
      I " = %[z] * " I " (f) #\n%[z] = [%[k]+" R "]\n" \
      END
#define PLAITS_VCF_STAGES(I, W) \
      PLAITS_VCF_CLIP(I, "", " #\n%[t] = [%[k]+0]") \
      I " = " I " - %[y] (f) #\n%[y] = [%[k]+8]\n" \
      I " = " I " - " W " (f)\n" \
      I " = " I " - %[b] (f)\n" \
      I " = " I " * %[y] (f) #\n%[y] = [%[k]+20]\n" \
      "%[z] = %[t] * " I " (f)\n" \
      I " = " I " * %[y] (f)\n" \
      "%[a] = %[a] + %[z] (f)\n" \
      "%[t] = %[t] * %[a] (f)\n" \
      "%[a] = %[z] + %[a] (f)\n" \
      "%[b] = %[b] + %[t] (f)\n" \
      "%[y] = %[b] * %[y] (f)\n" \
      "%[b] = %[t] + %[b] (f)\n" \
      /* High-pass AUX, then the first stage low-pass. */ \
      PLAITS_VCF_LIMIT(I, "") \
      PLAITS_VCF_CLIP(I, "", "") \
      PLAITS_VCF_LIMIT("%[y]", " #\n[%[aux]++=4] = " I) \
      PLAITS_VCF_CLIP("%[y]", " #\n" I " = [%[k]+12]", \
                      " #\n%[t] = [%[k]+0]") \
      I " = " I " * %[c] (f)\n" \
      I " = %[y] - " I " (f)\n" \
      "%[z] = %[t] * %[c] (f)\n" \
      I " = " I " - %[z] (f) #\n%[z] = [%[k]+16]\n" \
      I " = " I " - %[d] (f)\n" \
      I " = " I " * %[z] (f)\n" \
      "%[z] = %[t] * " I " (f)\n" \
      "%[c] = %[z] + %[c] (f)\n" \
      "%[t] = %[t] * %[c] (f)\n" \
      "%[c] = %[z] + %[c] (f)\n" \
      I " = %[t] + %[d] (f)\n" \
      "%[d] = %[t] + " I " (f)\n"
#define PLAITS_VCF_STORE(I) \
      I " = %[y] + " I " (f)\n" \
      "%[y] = %[z] * %[a] (f) #\n[%[out]++=4] = " I "\n"
// Between two frames of one pass, load the next sample a cycle before use.
#define PLAITS_VCF_NEXT(I, W) \
      W " = %[t] * %[a] (f)\n" \
      "%[t] = %[y] + " I " (f) #\n" I " = [%[out]+4]\n" \
      "%[y] = %[z] * %[a] (f) #\n[%[out]++=4] = %[t]\n"

// Filter with its own coefficients for every frame.
__attribute__((noinline)) void VirtualAnalogVCFEngine::FilterMoving(
    Coefficients* c, float* out, float* aux, size_t size) {
  static_assert(__builtin_offsetof(Coefficients, g) == 0 &&
                __builtin_offsetof(Coefficients, r0) == 4 &&
                __builtin_offsetof(Coefficients, h0) == 8 &&
                __builtin_offsetof(Coefficients, r1) == 12 &&
                __builtin_offsetof(Coefficients, h1) == 16 &&
                __builtin_offsetof(Coefficients, gain) == 20 &&
                __builtin_offsetof(Coefficients, stage2_gain) == 24 &&
                __builtin_offsetof(Coefficients, nine) == 28,
                "R3 VCF coefficients");
  float a = stage_[0].state_1, b = stage_[0].state_2;
  float u = stage_[1].state_1, v = stage_[1].state_2;
  float x, y, z, t, w;
  float* const end = out + size;
  __asm__ volatile(
      "%[t] = [%[k]+0]\n"
      "%[z] = [%[k]+4]\n"
      "%[y] = %[z] * %[a] (f)\n"
      ".Lvcf_moving%=:\n"
      PLAITS_VCF_LOAD("%[x]", "%[w]")
      PLAITS_VCF_FRAME("%[x]", "%[w]", "32", "36",
          PLAITS_VCF_STORE("%[x]") "%[k] = %[k] + 32\n")
      "if (%[out] != %[end]) goto .Lvcf_moving%=\n"
      : [out] "+&w"(out), [aux] "+&w"(aux), [k] "+&w"(c), [a] "+&r"(a),
        [b] "+&r"(b), [c] "+&r"(u), [d] "+&r"(v), [x] "=&w"(x),
        [y] "=&w"(y), [z] "=&w"(z), [t] "=&w"(t), [w] "=&w"(w)
      : [end] "r"(end), [plus] "r"(3.0f), [minus] "r"(-3.0f),
        [base] "r"(27.0f)
      : "cc", "memory");
  stage_[0].state_1 = a; stage_[0].state_2 = b;
  stage_[1].state_1 = u; stage_[1].state_2 = v;
}
#endif

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// The held filter without its second stage in the mix. The gain of zero
// still scales the stage's output, for the sign of a zero sum.
__attribute__((noinline)) void VirtualAnalogVCFEngine::FilterFirst(
    const Coefficients* c, float* out, float* aux, size_t size) {
  float a = stage_[0].state_1, b = stage_[0].state_2;
  float u = stage_[1].state_1, v = stage_[1].state_2;
  float x, y, z, t, w;
  float* const end = out + size;
  __asm__ volatile(
      "%[z] = [%[k]+4]\n"
      "%[t] = [%[k]+0]\n"
      "%[y] = %[z] * %[a] (f)\n"
      ".Lvcf_first%=:\n"
      PLAITS_VCF_LOAD("%[x]", "%[w]")
      PLAITS_VCF_STAGES("%[x]", "%[w]")
      "%[z] = [%[k]+24]\n"
      "%[t] = [%[k]+0]\n"
      "%[x] = %[z] * %[x] (f) #\n%[z] = [%[k]+4]\n"
      PLAITS_VCF_STORE("%[x]")
      "if (%[out] != %[end]) goto .Lvcf_first%=\n"
      : [out] "+&w"(out), [aux] "+&w"(aux), [a] "+&r"(a),
        [b] "+&r"(b), [c] "+&r"(u), [d] "+&r"(v), [x] "=&w"(x),
        [y] "=&w"(y), [z] "=&w"(z), [t] "=&w"(t), [w] "=&w"(w)
      : [k] "w"(c), [end] "r"(end), [plus] "r"(3.0f), [minus] "r"(-3.0f),
        [base] "r"(27.0f)
      : "cc", "memory");
  stage_[0].state_1 = a; stage_[0].state_2 = b;
  stage_[1].state_1 = u; stage_[1].state_2 = v;
}
#endif

// Render one oscillator, straight from a held block when it can.
static __attribute__((noinline)) void RenderOscillator(
    VariableShapeOscillator* oscillator, float f, float pw, float shape,
    RunMode mode, float gain, float* temp, float* out, size_t size) {
  if (VariableShapeOscillator::TryHeld<false>(
          oscillator, 0.0f, f, pw, shape, mode, gain, out, size)) {
    return;
  }
  const bool direct = mode == RUN_WRITE && gain == 1.0f;
  oscillator->RenderMovingVcf(f, pw, shape, direct ? out : temp, size);
  if (direct || mode == RUN_SKIP) return;
  for (size_t i = 0; i < size; ++i) {
    const float x = temp[i] * gain;
    out[i] = mode == RUN_ADD ? out[i] + x : x;
  }
}

// Render the filter's input. Returns true if the filter holds, with its
// coefficients, or false once a moving block has been filtered as well.
__attribute__((noinline)) bool VirtualAnalogVCFEngine::Prepare(
    VirtualAnalogVCFEngine* self, const EngineParameters& parameters,
    float* out, float* aux, size_t size, Coefficients* c) {
  // VA Oscillator (saw or PW square) + sub
  const float f0 = NoteToFrequency(parameters.note);

  float shape = (parameters.morph - 0.25f) * 2.0f + 0.5f;
  shape = FiniteClamp(shape, 0.5f, 1.0f);

  float pw = (parameters.morph - 0.5f) * 2.0f + 0.5f;
  if (parameters.morph > 0.75f) {
    pw = 2.5f - parameters.morph * 2.0f;
  }
  pw = FiniteClamp(pw, 0.5f, 0.98f);
  
  float sub_gain = FiniteMax(
      __builtin_fabsf(parameters.morph - 0.5f) - 0.3f, 0.0f) * 5.0f;

  const float cutoff = f0 * SemitonesToRatio(
      (parameters.timbre - 0.2f) * 120.0f);

  float stage2_gain = 1.0f - (parameters.harmonics - 0.4f) * 4.0f;
  stage2_gain = FiniteClamp(stage2_gain, 0.0f, 1.0f);
  
  const float resonance = 2.667f * \
      FiniteMax(
          __builtin_fabsf(parameters.harmonics - 0.5f) - 0.125f, 0.0f);
  const float resonance_sqr = resonance * resonance;
  const float q = resonance_sqr * resonance_sqr * 48.0f;
  float gain = (parameters.harmonics - 0.7f) + 0.85f;
  gain = FiniteClamp(gain, 0.7f - resonance_sqr * 0.3f, 1.0f);

  // Leave out the sub oscillator while it stays silent.
  const RunMode sub_mode = sub_gain != 0.0f || self->previous_sub_gain_ != 0.0f
      ? RUN_ADD : RUN_SKIP;

  ParameterInterpolator sub_gain_modulation(
      &self->previous_sub_gain_, sub_gain, size);
  ParameterInterpolator cutoff_modulation(
      &self->previous_cutoff_, cutoff, size);
  ParameterInterpolator stage2_gain_modulation(
      &self->previous_stage2_gain_, stage2_gain, size);
  ParameterInterpolator q_modulation(
      &self->previous_q_, q, size);
  ParameterInterpolator gain_modulation(&self->previous_gain_, gain, size);
  
  // A ramp whose first rounded addition stays at its stored value will
  // produce that value throughout the block. A sweep that ends at zero keeps
  // moving for several more blocks, by less and less. Track such a tail
  // exactly, without treating the whole filter as moving.
  const bool sub_holds =
      sub_gain_modulation.subsample(1.0f) == self->previous_sub_gain_;
  const bool q_holds = q_modulation.subsample(1.0f) == self->previous_q_;
  // The filter only sees q through sums with 0.5, which absorb a q this small.
  const bool fixed =
      cutoff_modulation.subsample(1.0f) == self->previous_cutoff_ &&
      (q_holds || (__builtin_fabsf(self->previous_q_) < 1e-8f &&
                   __builtin_fabsf(q) < 1e-8f));
  const bool held = fixed &&
      gain_modulation.subsample(1.0f) == self->previous_gain_ &&
      stage2_gain_modulation.subsample(1.0f) == self->previous_stage2_gain_;
  if (held) {
    gain = gain_modulation.Next();
    c->gain = gain;
    c->stage2_gain = stage2_gain_modulation.Next();
  }
  // The filter writes AUX after the oscillators, so the mix can use it for
  // scratch.
  RenderOscillator(&self->oscillator_, f0, pw, shape, RUN_WRITE,
                   held && sub_mode == RUN_SKIP ? gain : 1.0f, aux, out, size);
  // A silent sub adds zeros, and the oscillator never writes a negative zero.
  // Under a moving gain it renders at unity into AUX.
  RenderOscillator(&self->sub_oscillator_, f0 * 0.501f, 0.5f, 1.0f,
                   sub_holds ? sub_mode : RUN_WRITE,
                   sub_holds ? sub_gain_modulation.Next() : 1.0f, aux,
                   sub_holds ? out : aux, size);
  if (!sub_holds) {
#pragma clang loop unroll_count(4)
    for (size_t i = 0; i < size; ++i) {
      out[i] += aux[i] * sub_gain_modulation.Next();
    }
  }
  if (held) {
    if (sub_mode != RUN_SKIP) {
      float* x = out;
      for (size_t n = size >> 2; n; --n) {
        // Read all four first, so that products and stores overlap.
        float a = x[0], b = x[1], c = x[2], d = x[3];
        __asm__("" : "+r"(a), "+r"(b), "+r"(c), "+r"(d));
        x[0] = a * gain; x[1] = b * gain; x[2] = c * gain; x[3] = d * gain;
        x += 4;
      }
#pragma clang loop unroll(disable)
      for (size_t n = size & 3; n; --n) *x++ *= gain;
    }
    SetCoefficients(cutoff_modulation.Next(), q_modulation.Next(), c);
    if (!q_holds) {
#pragma clang loop unroll_count(4)
      for (size_t i = 1; i < size; ++i) q_modulation.Next();
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (c->stage2_gain == 0.0f) {
      c->nine = 9.0f;
      self->FilterFirst(c, out, aux, size);
      return false;
    }
#endif
    return true;
  }
  // Half a block at a time, to keep the stack below other models' peak.
  const size_t kMovingFrames = 6;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // The final iteration preloads g and r0 from the extra entry.
  Coefficients moving[kMovingFrames + 1];
#else
  Coefficients moving[kMovingFrames];
#endif
  Coefficients k;
  bool stale = true;
  do {
    const size_t n = size < kMovingFrames ? size : kMovingFrames;
    for (size_t i = 0; i < n; ++i) {
      Coefficients* const m = &moving[i];
      const float cutoff = cutoff_modulation.Next();
      const float q = q_modulation.Next();
      if (stale) {
        SetCoefficients(cutoff, q, &k);
        stale = !fixed;
      }
      *m = k;
      m->gain = gain_modulation.Next();
      m->stage2_gain = stage2_gain_modulation.Next();
      m->nine = 9.0f;
      out[i] *= m->gain;
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    moving[n].g = moving[n].r0 = 0.0f;
    self->FilterMoving(moving, out, aux, n);
#else
    for (size_t i = 0; i < n; ++i) self->Filter(moving[i], out + i, aux + i, 1);
#endif
    out += n;
    aux += n;
    size -= n;
  } while (size);
  return false;
}

#if FM1_PLAITS_VCF_RENDER_RAM
FM1_PLAITS_VCF_RAM_CODE
#endif
void VirtualAnalogVCFEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  // The held filter runs from RAM. Prepare runs from flash, beyond
  // direct call range. Both outputs feed the continuously running gate.
  auto prepare = &VirtualAnalogVCFEngine::Prepare;
#if defined(__clang__)
  __asm__ volatile("" : "+r"(prepare));
#endif
  Coefficients c;
  if (!prepare(this, parameters, out, aux, size, &c)) return;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  float a = stage_[0].state_1, b = stage_[0].state_2;
  float u = stage_[1].state_1, v = stage_[1].state_2;
  float x, y, z, t, w;
  c.nine = 9.0f;
  float* const end = out + size;
  __asm__ volatile(
      "%[t] = [%[k]+0]\n"
      "%[z] = [%[k]+4]\n"
      "%[y] = %[z] * %[a] (f)\n"
      "%[z] = %[end] - %[out]\n"
      PLAITS_VCF_LOAD("%[x]", "%[w]")
      "if ((%[z] & 4) != 0) goto .Lvcf_second%=\n"
      ".Lvcf%=:\n"
      PLAITS_VCF_LOAD("%[x]", "%[w]")
      PLAITS_VCF_FRAME("%[x]", "%[w]", "0", "4",
          PLAITS_VCF_NEXT("%[x]", "%[w]"))
      ".Lvcf_second%=:\n"
      PLAITS_VCF_FRAME("%[x]", "%[w]", "0", "4", PLAITS_VCF_STORE("%[x]"))
      "if (%[out] != %[end]) goto .Lvcf%=\n"
      : [out] "+&w"(out), [aux] "+&w"(aux), [a] "+&r"(a), [b] "+&r"(b),
        [c] "+&r"(u), [d] "+&r"(v), [x] "=&w"(x), [y] "=&w"(y),
        [z] "=&w"(z), [t] "=&w"(t), [w] "=&w"(w)
      : [k] "w"(&c), [end] "r"(end), [plus] "r"(3.0f), [minus] "r"(-3.0f),
        [base] "r"(27.0f)
      : "cc", "memory");
  stage_[0].state_1 = a; stage_[0].state_2 = b;
  stage_[1].state_1 = u; stage_[1].state_2 = v;
#else
  Filter(c, out, aux, size);
#endif
}

}  // namespace plaits
