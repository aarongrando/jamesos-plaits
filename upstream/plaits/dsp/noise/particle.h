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
// Random impulse train processed by a resonant filter.

#ifndef PLAITS_DSP_NOISE_PARTICLE_H_
#define PLAITS_DSP_NOISE_PARTICLE_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/utils/random.h"
#include "plaits/dsp/dsp.h"

namespace plaits {

/* Same LCG as Random::GetWord(), but advances a caller-owned state so a
 * ParticleEngine render only selects its per-core stream at its boundaries. */
inline uint32_t ParticleRandomWord(uint32_t* state) {
  *state = *state * 1664525L + 1013904223L;
  return *state;
}

inline float ParticleRandomFloat(uint32_t* state) {
  return static_cast<float>(ParticleRandomWord(state)) / 4294967296.0f;
}

inline float ParticleInverseSqrtGain(float x) {
  return 0.5f / stmlib::Sqrt(x);
}

inline float ParticleRandomFloatFromWord(uint32_t word) {
  return static_cast<float>(word) / 4294967296.0f;
}

/* Return the exact largest RNG word for which Random::GetFloat() <= density.
 * Positive integer-to-binary32 conversion rounds ties to even. Below 2^24,
 * every integer is exactly representable; above it, the largest accepted
 * word extends to the upper midpoint of density * 2^32, including the tie
 * only when that float's significand is even. Invalid/out-of-range densities
 * produce no random event; densities >= 1 are handled by the caller. */
inline bool ParticleRandomGateThreshold(float density, uint32_t* threshold) {
  static_assert(sizeof(float) == sizeof(uint32_t),
                "particle gate threshold requires binary32 floats");
  if (!(density >= 0.0f && density < 1.0f)) return false;

  const float scaled_density = density * 4294967296.0f;
  uint32_t scaled_bits;
  __builtin_memcpy(&scaled_bits, &scaled_density, sizeof(scaled_bits));
  const uint32_t exponent = (scaled_bits >> 23) & 0xffu;
  uint32_t max_word = static_cast<uint32_t>(scaled_density);
  if (exponent >= 151u) {
    const uint32_t half_ulp = 1u << (exponent - 151u);
    max_word += half_ulp - (scaled_bits & 1u);
  }
  *threshold = max_word;
  return true;
}
struct ParticleRandomGate {
  // A word draws an impulse if (word | fixed) <= threshold.
  uint32_t threshold;
  uint32_t fixed;  // Not zero if either every word does or none.
};

inline ParticleRandomGate PrepareParticleRandomGate(float density) {
  ParticleRandomGate gate;
  gate.fixed = 1u;
  gate.threshold = 0xffffffffu;
  if (!(density >= 1.0f)) {
    gate.threshold = 0u;
    if (ParticleRandomGateThreshold(density, &gate.threshold)) {
      gate.fixed = 0u;
    }
  }
  return gate;
}

// Six resonators ring into one low-pass filter. Each frame feeds the sum of
// the band-pass outputs, added in order, to the filter.
struct ParticleRing {
  static const int kCount = 6;
  static const size_t kFrames = 4;  // The unit of RenderFrames().

  // Both structures are addressed by offset in RenderFrames().
  struct Resonator {
    float s1, s2;
    float r, g, h;
  };
  struct LowPass {
    float s1, s2;
    float g, r, h;
  };

  Resonator resonator[kCount];
  LowPass low_pass;

  // Render one frame. Bit i of `struck` gives resonator i the input in[i].
  inline __attribute__((always_inline)) float RenderFrame(
      uint32_t struck, const float* in) {
    float sum = 0.0f;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (int i = 0; i < kCount; ++i) {
      Resonator& p = resonator[i];
      const float x = (struck >> i) & 1u ? in[i] : 0.0f;
      sum += stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_BAND_PASS>(
          x, p.r, p.g, p.h, p.s1, p.s2);
    }
    LowPass& f = low_pass;
    return stmlib::Svf::ProcessSample<stmlib::FILTER_MODE_LOW_PASS>(
        sum, f.r, f.g, f.h, f.s1, f.s2);
  }

  // Render `units` times kFrames frames without an impulse. Returns the end.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  inline __attribute__((always_inline)) float* RenderFrames(
      float* out, size_t units) {
    static_assert(sizeof(Resonator) == 20 && sizeof(LowPass) == 20,
                  "R3 particle layout");
    // Short offsets reach every resonator from the middle.
    register Resonator* ring __asm__("r0") = &resonator[kCount / 2];
    register LowPass* filter __asm__("r1") = &low_pass;
    register float* o __asm__("r2") = out;
    register size_t left __asm__("r14") = units;
    // Each # pairs a load or store with the arithmetic before it. Rounding to
    // nearest is symmetric, so a resonator without an input can form its
    // high-pass sum with the opposite sign and subtract it later:
    //   u = g * (h * (r * s1 + g * s1 + s2)), band = s1 - u, s1 = band - u
    //   v = g * band, s2 = v + (s2 + v)
    // The first resonator of the next unit is loaded on the way.
    __asm__ volatile(
      "r3 = [r0+-48]\n"
      "r6 = [r0+-60]\n"
      "r7 = [r0+-56]\n"
      ".Lring%=:\n"
      "r8 = r3 * r6 (f) #\n"
      "r4 = [r0+-52]\n"
      "r9 = r4 * r6 (f) #\n"
      "r4 = [r0+-44]\n"
      "r5 = r9 + r8 (f)\n"
      "r8 = r7 + r5 (f) #\n"
      "r5 = [r0+-52]\n"
      "r8 = r4 * r8 (f) #\n"
      "r4 = [r0+-44]\n"
      "r8 = r3 * r8 (f)\n"
      "r9 = r6 - r8 (f) #\n"
      "r6 = [r0+-48]\n"
      "r10 = r3 * r9 (f)\n"
      "r3 = r9 - r8 (f)\n"
      "r7 = r7 + r10 (f)\n"
      "r8 = r5 * r3 (f)\n"
      "r10 = r10 + r7 (f)\n"
      "r11 = r6 * r3 (f) #\n"
      "r5 = [r0+-44]\n"
      "r7 = r8 + r11 (f)\n"
      "r7 = r10 + r7 (f)\n"
      "r8 = r4 * r7 (f) #\n"
      "r4 = [r0+-52]\n"
      "r8 = r6 * r8 (f)\n"
      "r11 = r3 - r8 (f) #\n"
      "r3 = [r0+-48]\n"
      "r12 = r6 * r11 (f)\n"
      "r8 = r11 - r8 (f)\n"
      "r10 = r10 + r12 (f)\n"
      "r13 = r4 * r8 (f)\n"
      "r10 = r12 + r10 (f)\n"
      "r12 = r3 * r8 (f) #\n"
      "r4 = [r0+-52]\n"
      "r12 = r13 + r12 (f)\n"
      "r12 = r10 + r12 (f) #\n"
      "r6 = [r0+-48]\n"
      "r5 = r5 * r12 (f)\n"
      "r5 = r3 * r5 (f)\n"
      "r8 = r8 - r5 (f) #\n"
      "r7 = [r0+-44]\n"
      "r3 = r3 * r8 (f)\n"
      "r12 = r8 - r5 (f)\n"
      "r5 = r10 + r3 (f)\n"
      "r4 = r4 * r12 (f)\n"
      "r10 = r3 + r5 (f)\n"
      "r13 = r6 * r12 (f) #\n"
      "r5 = [r0+-40]\n"
      "r13 = r4 + r13 (f) #\n"
      "r4 = [r0+-28]\n"
      "r13 = r10 + r13 (f) #\n"
      "r3 = [r0+-32]\n"
      "r13 = r7 * r13 (f)\n"
      "r13 = r6 * r13 (f) #\n"
      "r7 = [r0+-36]\n"
      "r12 = r12 - r13 (f)\n"
      "r15 = r3 * r5 (f)\n"
      "r3 = r12 - r13 (f)\n"
      "r6 = r6 * r12 (f)\n"
      "r13 = r4 * r5 (f) #\n"
      "[r0+-60] = r3\n"
      "r3 = r10 + r6 (f)\n"
      "r10 = r15 + r13 (f)\n"
      "r6 = r6 + r3 (f) #\n"
      "r3 = [r0+-24]\n"
      "r10 = r7 + r10 (f) #\n"
      "[r0+-56] = r6\n"
      "r10 = r3 * r10 (f) #\n"
      "r3 = [r0+-24]\n"
      "r10 = r4 * r10 (f) #\n"
      "r6 = [r0+-32]\n"
      "r13 = r5 - r10 (f) #\n"
      "r5 = [r0+-28]\n"
      "r4 = r4 * r13 (f)\n"
      "r9 = r9 + r13 (f)\n"
      "r10 = r13 - r10 (f)\n"
      "r7 = r7 + r4 (f)\n"
      "r13 = r6 * r10 (f)\n"
      "r15 = r4 + r7 (f)\n"
      "r6 = r5 * r10 (f) #\n"
      "r4 = [r0+-24]\n"
      "r13 = r13 + r6 (f)\n"
      "r13 = r15 + r13 (f) #\n"
      "r6 = [r0+-32]\n"
      "r13 = r3 * r13 (f)\n"
      "r3 = r5 * r13 (f)\n"
      "r10 = r10 - r3 (f) #\n"
      "r7 = [r0+-28]\n"
      "r5 = r5 * r10 (f)\n"
      "r13 = r10 - r3 (f)\n"
      "r15 = r15 + r5 (f)\n"
      "r10 = r11 + r10 (f)\n"
      "r11 = r5 + r15 (f)\n"
      "r15 = r7 * r13 (f) #\n"
      "r5 = [r0+-28]\n"
      "r6 = r6 * r13 (f) #\n"
      "r3 = [r0+-32]\n"
      "r15 = r6 + r15 (f)\n"
      "r15 = r11 + r15 (f) #\n"
      "r6 = [r0+-24]\n"
      "r4 = r4 * r15 (f)\n"
      "r4 = r7 * r4 (f)\n"
      "r13 = r13 - r4 (f)\n"
      "r15 = r7 * r13 (f)\n"
      "r8 = r8 + r13 (f)\n"
      "r7 = r11 + r15 (f)\n"
      "r11 = r13 - r4 (f)\n"
      "r13 = r15 + r7 (f)\n"
      "r4 = r3 * r11 (f)\n"
      "r15 = r5 * r11 (f) #\n"
      "r3 = [r0+-20]\n"
      "r15 = r4 + r15 (f) #\n"
      "r4 = [r0+-8]\n"
      "r15 = r13 + r15 (f) #\n"
      "r7 = [r0+-12]\n"
      "r15 = r6 * r15 (f)\n"
      "r6 = r5 * r15 (f)\n"
      "r15 = r7 * r3 (f)\n"
      "r11 = r11 - r6 (f) #\n"
      "r7 = [r0+-4]\n"
      "r6 = r11 - r6 (f)\n"
      "r12 = r12 + r11 (f)\n"
      "r6 = r4 * r3 (f) #\n"
      "[r0+-40] = r6\n"
      "r11 = r5 * r11 (f) #\n"
      "r5 = [r0+-16]\n"
      "r15 = r15 + r6 (f)\n"
      "r6 = r13 + r11 (f)\n"
      "r13 = r5 + r15 (f)\n"
      "r6 = r11 + r6 (f)\n"
      "r11 = r7 * r13 (f)\n"
      "r6 = r4 * r11 (f) #\n"
      "[r0+-36] = r6\n"
      "r11 = r3 - r6 (f) #\n"
      "r3 = [r0+-12]\n"
      "r13 = r4 * r11 (f) #\n"
      "r4 = [r0+-4]\n"
      "r15 = r5 + r13 (f) #\n"
      "r5 = [r0+-8]\n"
      "r13 = r13 + r15 (f)\n"
      "r15 = r11 - r6 (f)\n"
      "r9 = r9 + r11 (f)\n"
      "r3 = r3 * r15 (f)\n"
      "r11 = r5 * r15 (f) #\n"
      "r6 = [r0+-4]\n"
      "r11 = r3 + r11 (f) #\n"
      "r3 = [r0+-8]\n"
      "r7 = r13 + r11 (f)\n"
      "r11 = r4 * r7 (f)\n"
      "r4 = r5 * r11 (f)\n"
      "r11 = r15 - r4 (f) #\n"
      "r7 = [r0+-12]\n"
      "r15 = r5 * r11 (f)\n"
      "r4 = r11 - r4 (f)\n"
      "r5 = r13 + r15 (f)\n"
      "r10 = r10 + r11 (f)\n"
      "r11 = r15 + r5 (f)\n"
      "r13 = r7 * r4 (f)\n"
      "r15 = r3 * r4 (f) #\n"
      "r5 = [r0+-12]\n"
      "r7 = r13 + r15 (f)\n"
      "r13 = r11 + r7 (f)\n"
      "r13 = r6 * r13 (f) #\n"
      "r6 = [r0+-8]\n"
      "r13 = r3 * r13 (f) #\n"
      "r7 = [r0+-4]\n"
      "r4 = r4 - r13 (f)\n"
      "r13 = r4 - r13 (f)\n"
      "r15 = r3 * r4 (f)\n"
      "r8 = r8 + r4 (f)\n"
      "r11 = r11 + r15 (f)\n"
      "r4 = r5 * r13 (f)\n"
      "r11 = r15 + r11 (f)\n"
      "r15 = r6 * r13 (f) #\n"
      "r5 = [r0+0]\n"
      "r15 = r4 + r15 (f) #\n"
      "r4 = [r0+12]\n"
      "r15 = r11 + r15 (f) #\n"
      "r3 = [r0+8]\n"
      "r15 = r7 * r15 (f)\n"
      "r7 = r6 * r15 (f)\n"
      "r15 = r3 * r5 (f)\n"
      "r13 = r13 - r7 (f) #\n"
      "r3 = [r0+16]\n"
      "r7 = r13 - r7 (f)\n"
      "r12 = r12 + r13 (f)\n"
      "r13 = r6 * r13 (f) #\n"
      "r6 = [r0+4]\n"
      "r7 = r4 * r5 (f) #\n"
      "[r0+-20] = r7\n"
      "r11 = r11 + r13 (f)\n"
      "r15 = r15 + r7 (f)\n"
      "r7 = r13 + r11 (f)\n"
      "r11 = r6 + r15 (f)\n"
      "r11 = r3 * r11 (f) #\n"
      "[r0+-16] = r7\n"
      "r11 = r4 * r11 (f) #\n"
      "r3 = [r0+12]\n"
      "r13 = r5 - r11 (f) #\n"
      "r5 = [r0+16]\n"
      "r9 = r9 + r13 (f) #\n"
      "r7 = [r0+8]\n"
      "r15 = r4 * r13 (f)\n"
      "r4 = r13 - r11 (f)\n"
      "r11 = r6 + r15 (f)\n"
      "r13 = r7 * r4 (f)\n"
      "r11 = r15 + r11 (f)\n"
      "r15 = r3 * r4 (f) #\n"
      "r6 = [r0+8]\n"
      "r7 = r13 + r15 (f)\n"
      "r13 = r11 + r7 (f)\n"
      "r13 = r5 * r13 (f) #\n"
      "r5 = [r0+16]\n"
      "r13 = r3 * r13 (f) #\n"
      "r7 = [r0+12]\n"
      "r4 = r4 - r13 (f)\n"
      "r3 = r3 * r4 (f)\n"
      "r13 = r4 - r13 (f)\n"
      "r10 = r10 + r4 (f)\n"
      "r11 = r11 + r3 (f)\n"
      "r4 = r6 * r13 (f)\n"
      "r11 = r3 + r11 (f)\n"
      "r15 = r7 * r13 (f) #\n"
      "r3 = [r0+8]\n"
      "r4 = r4 + r15 (f)\n"
      "r15 = r11 + r4 (f) #\n"
      "r4 = [r0+16]\n"
      "r5 = r5 * r15 (f)\n"
      "r15 = r7 * r5 (f) #\n"
      "r5 = [r0+12]\n"
      "r6 = r13 - r15 (f)\n"
      "r7 = r7 * r6 (f)\n"
      "r13 = r6 - r15 (f)\n"
      "r11 = r11 + r7 (f)\n"
      "r8 = r8 + r6 (f)\n"
      "r11 = r7 + r11 (f)\n"
      "r3 = r3 * r13 (f)\n"
      "r15 = r5 * r13 (f) #\n"
      "r6 = [r0+20]\n"
      "r15 = r3 + r15 (f) #\n"
      "r3 = [r0+32]\n"
      "r15 = r11 + r15 (f) #\n"
      "r7 = [r0+28]\n"
      "r15 = r4 * r15 (f)\n"
      "r4 = r5 * r15 (f)\n"
      "r15 = r7 * r6 (f)\n"
      "r13 = r13 - r4 (f) #\n"
      "r7 = [r0+36]\n"
      "r4 = r13 - r4 (f)\n"
      "r12 = r12 + r13 (f)\n"
      "r4 = r3 * r6 (f) #\n"
      "[r0+0] = r4\n"
      "r13 = r5 * r13 (f) #\n"
      "r5 = [r0+24]\n"
      "r15 = r15 + r4 (f)\n"
      "r4 = r11 + r13 (f)\n"
      "r11 = r5 + r15 (f)\n"
      "r4 = r13 + r4 (f)\n"
      "r4 = r7 * r11 (f) #\n"
      "[r0+4] = r4\n"
      "r11 = r3 * r4 (f) #\n"
      "r4 = [r0+32]\n"
      "r13 = r6 - r11 (f) #\n"
      "r6 = [r0+36]\n"
      "r7 = r13 - r11 (f)\n"
      "r11 = r3 * r13 (f) #\n"
      "r3 = [r0+28]\n"
      "r15 = r5 + r11 (f)\n"
      "r9 = r9 + r13 (f)\n"
      "r11 = r11 + r15 (f)\n"
      "r13 = r3 * r7 (f)\n"
      "r15 = r4 * r7 (f) #\n"
      "r5 = [r0+32]\n"
      "r3 = r13 + r15 (f)\n"
      "r13 = r11 + r3 (f)\n"
      "r13 = r6 * r13 (f) #\n"
      "r3 = [r0+28]\n"
      "r13 = r4 * r13 (f) #\n"
      "r6 = [r0+36]\n"
      "r7 = r7 - r13 (f)\n"
      "r15 = r4 * r7 (f)\n"
      "r13 = r7 - r13 (f)\n"
      "r10 = r10 + r7 (f)\n"
      "r4 = r11 + r15 (f)\n"
      "r3 = r3 * r13 (f)\n"
      "r11 = r15 + r4 (f)\n"
      "r15 = r5 * r13 (f) #\n"
      "r4 = [r0+36]\n"
      "r15 = r3 + r15 (f)\n"
      "r15 = r11 + r15 (f) #\n"
      "r3 = [r0+28]\n"
      "r6 = r6 * r15 (f)\n"
      "r6 = r5 * r6 (f)\n"
      "r13 = r13 - r6 (f) #\n"
      "r7 = [r0+32]\n"
      "r15 = r5 * r13 (f)\n"
      "r8 = r8 + r13 (f)\n"
      "r11 = r11 + r15 (f)\n"
      "r13 = r13 - r6 (f)\n"
      "r11 = r15 + r11 (f)\n"
      "r15 = r3 * r13 (f)\n"
      "r3 = r7 * r13 (f) #\n"
      "r5 = [r0+40]\n"
      "r15 = r15 + r3 (f) #\n"
      "r3 = [r0+52]\n"
      "r15 = r11 + r15 (f) #\n"
      "r6 = [r0+48]\n"
      "r4 = r4 * r15 (f)\n"
      "r15 = r6 * r5 (f)\n"
      "r6 = r7 * r4 (f) #\n"
      "r4 = [r0+56]\n"
      "r13 = r13 - r6 (f)\n"
      "r6 = r13 - r6 (f)\n"
      "r12 = r12 + r13 (f)\n"
      "r13 = r7 * r13 (f) #\n"
      "r7 = [r0+44]\n"
      "r6 = r3 * r5 (f) #\n"
      "[r0+20] = r6\n"
      "r11 = r11 + r13 (f)\n"
      "r15 = r15 + r6 (f)\n"
      "r6 = r13 + r11 (f)\n"
      "r6 = r7 + r15 (f) #\n"
      "[r0+24] = r6\n"
      "r11 = r4 * r6 (f) #\n"
      "r4 = [r0+48]\n"
      "r11 = r3 * r11 (f) #\n"
      "r6 = [r0+52]\n"
      "r13 = r5 - r11 (f) #\n"
      "r5 = [r0+56]\n"
      "r3 = r3 * r13 (f)\n"
      "r9 = r9 + r13 (f)\n"
      "r11 = r13 - r11 (f)\n"
      "r7 = r7 + r3 (f)\n"
      "r13 = r4 * r11 (f)\n"
      "r4 = r3 + r7 (f)\n"
      "r15 = r6 * r11 (f) #\n"
      "r3 = [r0+56]\n"
      "r7 = r13 + r15 (f)\n"
      "r13 = r4 + r7 (f) #\n"
      "r7 = [r0+52]\n"
      "r13 = r5 * r13 (f)\n"
      "r13 = r6 * r13 (f)\n"
      "r11 = r11 - r13 (f) #\n"
      "r5 = [r0+48]\n"
      "r15 = r6 * r11 (f)\n"
      "r6 = r11 - r13 (f)\n"
      "r13 = r4 + r15 (f)\n"
      "r10 = r10 + r11 (f)\n"
      "r11 = r15 + r13 (f)\n"
      "r13 = r5 * r6 (f)\n"
      "r15 = r7 * r6 (f) #\n"
      "r4 = [r0+48]\n"
      "r13 = r13 + r15 (f)\n"
      "r13 = r11 + r13 (f) #\n"
      "r5 = [r0+56]\n"
      "r13 = r3 * r13 (f)\n"
      "r3 = r7 * r13 (f)\n"
      "r13 = r6 - r3 (f) #\n"
      "r6 = [r0+52]\n"
      "r7 = r7 * r13 (f)\n"
      "r8 = r8 + r13 (f)\n"
      "r11 = r11 + r7 (f)\n"
      "r13 = r13 - r3 (f)\n"
      "r11 = r7 + r11 (f)\n"
      "r15 = r4 * r13 (f)\n"
      "r3 = r6 * r13 (f) #\n"
      "r4 = [r1+4]\n"
      "r15 = r15 + r3 (f) #\n"
      "r3 = [r1+8]\n"
      "r15 = r11 + r15 (f) #\n"
      "r7 = [r1+0]\n"
      "r15 = r5 * r15 (f) #\n"
      "r5 = [r1+12]\n"
      "r15 = r6 * r15 (f)\n"
      "r5 = r5 * r7 (f)\n"
      "r13 = r13 - r15 (f)\n"
      "r9 = r9 - r5 (f)\n"
      "r5 = r13 - r15 (f)\n"
      "r15 = r6 * r13 (f) #\n"
      "r6 = [r1+16]\n"
      "r5 = r3 * r7 (f) #\n"
      "[r0+40] = r5\n"
      "r11 = r11 + r15 (f)\n"
      "r9 = r9 - r5 (f)\n"
      "r5 = r15 + r11 (f)\n"
      "r9 = r9 - r4 (f)\n"
      "r11 = r12 + r13 (f) #\n"
      "[r0+44] = r5\n"
      "r9 = r6 * r9 (f) #\n"
      "r5 = [r1+16]\n"
      "r9 = r3 * r9 (f) #\n"
      "r6 = [r1+8]\n"
      "r12 = r7 + r9 (f) #\n"
      "r7 = [r1+12]\n"
      "r13 = r3 * r12 (f)\n"
      "r9 = r9 + r12 (f)\n"
      "r4 = r4 + r13 (f)\n"
      "r12 = r7 * r9 (f)\n"
      "r13 = r13 + r4 (f) #\n"
      "[r2++=4] = r4\n"
      "r10 = r10 - r12 (f) #\n"
      "r4 = [r1+16]\n"
      "r12 = r6 * r9 (f) #\n"
      "r3 = [r1+8]\n"
      "r7 = r10 - r12 (f)\n"
      "r7 = r7 - r13 (f)\n"
      "r10 = r5 * r7 (f) #\n"
      "r5 = [r1+12]\n"
      "r7 = r6 * r10 (f)\n"
      "r9 = r9 + r7 (f)\n"
      "r6 = r6 * r9 (f)\n"
      "r9 = r7 + r9 (f)\n"
      "r7 = r13 + r6 (f)\n"
      "r10 = r5 * r9 (f)\n"
      "r5 = r6 + r7 (f) #\n"
      "[r2++=4] = r7\n"
      "r8 = r8 - r10 (f) #\n"
      "r6 = [r1+16]\n"
      "r10 = r3 * r9 (f) #\n"
      "r7 = [r1+12]\n"
      "r8 = r8 - r10 (f)\n"
      "r8 = r8 - r5 (f)\n"
      "r4 = r4 * r8 (f)\n"
      "r8 = r3 * r4 (f) #\n"
      "r4 = [r1+8]\n"
      "r9 = r9 + r8 (f)\n"
      "r10 = r3 * r9 (f)\n"
      "r3 = r8 + r9 (f)\n"
      "r5 = r5 + r10 (f)\n"
      "r7 = r7 * r3 (f)\n"
      "r8 = r4 * r3 (f) #\n"
      "[r2++=4] = r5\n"
      "r7 = r11 - r7 (f)\n"
      "r5 = r10 + r5 (f)\n"
      "r8 = r7 - r8 (f)\n"
      "r8 = r8 - r5 (f)\n"
      "r8 = r6 * r8 (f)\n"
      "r8 = r4 * r8 (f) #\n"
      "r6 = [r0+-60]\n"
      "r9 = r3 + r8 (f)\n"
      "r3 = r8 + r9 (f) #\n"
      "r7 = [r0+-56]\n"
      "r4 = r4 * r9 (f) #\n"
      "[r1+0] = r3\n"
      "r5 = r5 + r4 (f) #\n"
      "r3 = [r0+-48]\n"
      "r4 = r4 + r5 (f) #\n"
      "[r2++=4] = r5\n"
      "[r1+4] = r4\n"
      "if (--r14 != 0) goto .Lring%=\n"
      : "+r"(o), "+r"(left)
      : "r"(ring), "r"(filter)
      : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
        "r13", "r15", "memory", "cc");
    return o;
  }
#else
  float* RenderFrames(float* out, size_t units) {
    for (size_t left = units * kFrames; left; --left) {
      *out++ = RenderFrame(0u, nullptr);
    }
    return out;
  }
#endif
};

// Particles draw from the random sequence in turn: one word for each frame of
// a block and one more after it. Take the draws of up to `limit` pairs of
// particles while none makes an impulse, and leave the sequence at the start of
// the first pair with one. Also clear 4 frames of `aux` for each pair tried.
inline size_t SkipQuietPairs(
    size_t limit, uint32_t threshold, uint32_t* random_state, float* aux) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Word n + j is w * A(j) + C(j) for word n = w. With this offset added to w,
  // C(2) and C(3) all but vanish: the products alone are the words plus less
  // than kSlack. So take two words from each base, test their products against
  // a threshold raised by that much, and make the next base from one of them.
  // A rare false alarm only sends the pair to the exact draws.
  const uint32_t kSlack = 43254u;
  if (__builtin_expect(threshold >= 0u - kSlack, 0)) return 0;
  register float* clear __asm__("r0") = aux;
  register float zero __asm__("r1") = 0.0f;
  register size_t left __asm__("r2") = limit;
  register uint32_t factor_2 __asm__("r3") = 389569705u;
  register uint32_t base __asm__("r4") = *random_state * 4276115653u + 2905384840u;
  register uint32_t factor_3 __asm__("r7") = 2940799637u;
  register uint32_t next_2 __asm__("r8") = 2270564922u;
  register uint32_t next_3 __asm__("r9") = 2270555821u;
  __asm__ volatile(
      ".Lpair%=:\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r5, r6) #\n"
      "[r0++=4] = r1\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10) #\n"
      "[r0++=4] = r1\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10) #\n"
      "[r0++=4] = r1\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10) #\n"
      "[r0++=4] = r1\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r4 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r4, r10)\n"
      "r4 = r4 + r9\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r5 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r5, r10)\n"
      "r4 = r6 + r8\n"
      "r6 = r4 * r3\n"
      "r4 = r4 * r7\n"
      "r10 = umin(r6, r10)\n"
      "r10 = umin(r4, r10)\n"
      "r4 = r4 + r9\n"
      "if (r10 <= %[threshold]) goto .Levent%=\n"
      "if (--r2 != 0) goto .Lpair%=\n"
      ".Levent%=:\n"
      : "+r"(clear), "+r"(left), "+r"(base)
      : "r"(zero), "r"(factor_2), "r"(factor_3), "r"(next_2), "r"(next_3),
        [threshold] "r"(threshold + kSlack)
      : "r5", "r6", "r10", "memory", "cc");
  // An impulse leaves the sequence where its pair began, 25 words earlier.
  *random_state = left ? base * 4011951845u + 2469067326u
                       : base * 1664525u + 229854744u;
  return limit - left;
#else
  size_t quiet = 0;
  uint32_t state = *random_state;
  for (; quiet < limit; ++quiet) {
    for (int i = 0; i < 4; ++i) *aux++ = 0.0f;
    bool event = false;
    for (size_t i = 0; i < 2 * (kBlockSize + 1); ++i) {
      const uint32_t word = ParticleRandomWord(&state);
      event |= word <= threshold && i % (kBlockSize + 1) != kBlockSize;
    }
    if (event) break;
    *random_state = state;
  }
  return quiet;
#endif
}

}  // namespace plaits

#endif  // PLAITS_DSP_NOISE_PARTICLE_H_
