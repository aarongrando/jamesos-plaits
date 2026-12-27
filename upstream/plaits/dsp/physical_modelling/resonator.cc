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
#include <cstring>

#include "stmlib/dsp/cosine_oscillator.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/units.h"

#include "plaits/dsp/dsp.h"
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_MODAL_SMALL PLAITS_COLD_INIT_ATTR void Resonator::Init(float position, int resolution) {
  resolution_ = min(resolution, kMaxNumModes);

  coefficient_cache_valid_ = false;

  CosineOscillator amplitudes;
  amplitudes.Init<COSINE_OSCILLATOR_APPROXIMATE>(position);

  for (int i = 0; i < resolution_; ++i) {
    mode_amplitude_[i] = amplitudes.Next() * 0.25f;
  }

  mode_filters_.Init();
}

#if PLAITS_RESONATOR_BLOCK_KERNELS
static inline uint32_t Bits(float x) {
  union { float f; uint32_t u; } v = { x };
  return v.u;
}
#endif

inline float DampingQ(float damping) {
  const float q_sqrt = SemitonesToRatio(damping * 79.7f);
  return 500.0f * q_sqrt * q_sqrt;
}

inline __attribute__((always_inline)) float NthHarmonicCompensation(int n, float stiffness) {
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

#if PLAITS_RESONATOR_BLOCK_KERNELS && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// The impulse response of the low-pass filter. Without input, negating the
// high-pass output saves a subtraction. The states are never negative zero,
// so every output keeps its sign. Returns the sum of the magnitudes of the
// two initial states.
template<>
inline __attribute__((always_inline)) uint32_t ResonatorSvf<1>::ProcessClick(
    float impulse, float* out) {
  register Mode* m __asm__("r0") = mode_;
  register float* dst __asm__("r1") = out;
  register float x __asm__("r3") = impulse;
  register uint32_t bound __asm__("r2");
#define R3_CLICK(input) \
      "r11 = r6 * r4 (f)\n" input \
      "r11 = r11 + r5 (f)\n" \
      "r11 = r11 * r10 (f)\n" \
      "r11 = r7 * r11 (f)\n" \
      "r12 = r4 - r11 (f)\n" \
      "r4 = r12 - r11 (f)\n" \
      "r12 = r7 * r12 (f)\n" \
      "r5 = r12 + r5 (f)\n" \
      "r5 = r12 + r5 (f) #\n[r1++=4] = r5\n"
  __asm__ volatile(
      "r4 = [r0+16]\n"
      "r5 = [r0+20]\n"
      "r14 = 3 #\nr6 = [r0+4]\n"
      "r8 = r4 << 1 #\nr7 = [r0+8]\n"
      "r9 = r5 << 1\n"
      "r8 = r8 >> 1\n"
      "r9 = r9 >> 1\n"
      "r10 = r7 #\nr7 = [r0+0]\n"
      "r2 = r8 + r9 (f)\n"
      "r11 = r6 * r4 (f)\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lclick_first\n"
      ".Lclick:\n"
      "r11 = r6 * r4 (f)\n"
      ".Lclick_first:\n"
      "r11 = r11 + r5 (f)\n"
      "r11 = r11 * r10 (f)\n"
      "r11 = r7 * r11 (f)\n"
      "r12 = r4 - r11 (f)\n"
      "r4 = r12 - r11 (f)\n"
      "r12 = r7 * r12 (f)\n"
      "r5 = r12 + r5 (f)\n"
      "r5 = r12 + r5 (f) #\n[r1++=4] = r5\n"
      R3_CLICK("") R3_CLICK("") R3_CLICK("")
      "if (--r14 != 0) goto .Lclick\n"
      "[r0+16] = r4\n"
      "[r0+20] = r5\n"
      : "+r"(m), "+r"(dst), "=&r"(bound)
      : "r"(x)
      : "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r14",
        "cc", "memory");
#undef R3_CLICK
  return bound;
}

// Keep one mode in registers for all twelve samples. The low registers can
// issue a load or store beside another operation, so the end of one mode
// fetches the next.
//
// Once the click has died away, a ringing mode no longer feels it: every
// subtraction rounds to the value it has without any input. Those batches
// of four modes take a second path that omits it. See QuietMask.
//
// r0 points 48 bytes past the current mode, r2 and r3 are the partial sums
// and the output. The first batch may sum straight into the output.
//   Driven: r1 input, r4 r+g, r5 h, r6 g, r8 s1, r9 s2, r10 gain.
//   Quiet:  r8 input, r4 r+g, r5 h, r6 g, r1 s1, r9 s2, r10 gain.
#define R3_NO(n) "\n"
#define R3_LD_PARTIAL(n) " #\nr7 = [r2+" #n "]\n"
#define R3_ST_PARTIAL(n) " #\n[r2+" #n "] = r7\n"
#define R3_LD_G(n) " #\nr6 = [r0+-48]\n"

// One driven sample up to the band-pass output in r12.
#define R3_DRIVEN(n, load, read, free1, free2) \
    "r11 = r4 * r8 (f)" load(n) \
    "r11 = r7 - r11 (f)" free1 \
    "r11 = r11 - r9 (f)" read(n) \
    "r11 = r5 * r11 (f)" free2 \
    "r11 = r6 * r11 (f)\n" \
    "r12 = r8 + r11 (f)\n"
#define R3_DRIVEN_FIRST(n, load, free1, free2) \
    R3_DRIVEN(n, load, R3_NO, free1, free2) \
    "r7 = r10 * r12 (f)\n" \
    "r13 = r6 * r12 (f)"
#define R3_DRIVEN_MIDDLE(n, load, free1, free2) \
    R3_DRIVEN(n, load, R3_LD_PARTIAL, free1, free2) \
    "r13 = r10 * r12 (f)\n" \
    "r7 = r7 + r13 (f)\n" \
    "r13 = r6 * r12 (f)"
#define R3_DRIVEN_LAST(n, load, free1, free2) \
    R3_DRIVEN(n, load, R3_LD_PARTIAL, free1, free2) \
    "r14 = r10 * r12 (f)\n" \
    "r14 = r7 + r14 (f) #\nr7 = [r3+" #n "]\n" \
    "r13 = r6 * r12 (f)\n" \
    "r7 = r7 + r14 (f)"
#define R3_DRIVEN_STEP(sample, n, next, load, dest) \
    sample(n, load, "\n", "\n") "\n" \
    "r8 = r11 + r12 (f) #\n[" dest "+" #n "] = r7\n" \
    "r9 = r9 + r13 (f)\n" \
    "r9 = r13 + r9 (f) #\nr7 = [r1+" #next "]\n"
#define R3_DRIVEN_STEPS(sample, load, dest) \
    R3_DRIVEN_STEP(sample, 0, 4, load, dest) \
    R3_DRIVEN_STEP(sample, 4, 8, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 8, 12, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 12, 16, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 16, 20, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 20, 24, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 24, 28, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 28, 32, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 32, 36, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 36, 40, R3_NO, dest) \
    R3_DRIVEN_STEP(sample, 40, 44, R3_NO, dest)
// The last sample, then the coefficients and states of the next mode.
#define R3_DRIVEN_NEXT(sample) \
    sample(44, R3_NO, " #\nr4 = [r0+-8]\n", " #\nr5 = [r0+-4]\n") \
    " #\nr6 = [r0+-12]\n" \
    "r7 = r11 + r12 (f) #\n[r2+44] = r7\n" \
    "r9 = r9 + r13 (f) #\n[r0+-32] = r7\n" \
    "r7 = r13 + r9 (f)\n" \
    "r8 = r4 #\n[r0+-28] = r7\n" \
    "r9 = r5 #\nr4 = [r0+-20]\n" \
    "r10 = r6 #\nr5 = [r0+-16]\n" \
    "r0 = r0 + 24 #\nr7 = [r1+0]\n"

// The same without input. Negating the high-pass output saves an operation.
#define R3_QUIET(n, store, read, free1, free2) \
    "r11 = r4 * r1 (f)" store \
    "r11 = r11 + r9 (f)" read(n) \
    "r11 = r5 * r11 (f)" free1 \
    "r11 = r6 * r11 (f)" free2 \
    "r12 = r1 - r11 (f)\n"
#define R3_QUIET_FIRST(n, load, free1, free2) \
    R3_QUIET(n, load, R3_NO, free1, free2) \
    "r7 = r10 * r12 (f)\n" \
    "r13 = r6 * r12 (f)"
#define R3_QUIET_MIDDLE(n, load, free1, free2) \
    R3_QUIET(n, load, R3_LD_PARTIAL, free1, free2) \
    "r13 = r10 * r12 (f)\n" \
    "r7 = r7 + r13 (f)\n" \
    "r13 = r6 * r12 (f)"
#define R3_QUIET_LAST(n, load, free1, free2) \
    R3_QUIET(n, load, R3_LD_PARTIAL, free1, free2) \
    "r14 = r10 * r12 (f)\n" \
    "r14 = r7 + r14 (f) #\nr7 = [r3+" #n "]\n" \
    "r13 = r6 * r12 (f)\n" \
    "r7 = r7 + r14 (f)"
#define R3_QUIET_STEP(sample, n, load, dest) \
    sample(n, load, "\n", "\n") "\n" \
    "r1 = r12 - r11 (f) #\n[" dest "+" #n "] = r7\n" \
    "r9 = r9 + r13 (f)\n" \
    "r9 = r13 + r9 (f)\n"
#define R3_QUIET_STEPS(sample, load, dest) \
    R3_QUIET_STEP(sample, 0, load, dest) R3_QUIET_STEP(sample, 4, "\n", dest) \
    R3_QUIET_STEP(sample, 8, "\n", dest) R3_QUIET_STEP(sample, 12, "\n", dest) \
    R3_QUIET_STEP(sample, 16, "\n", dest) R3_QUIET_STEP(sample, 20, "\n", dest) \
    R3_QUIET_STEP(sample, 24, "\n", dest) R3_QUIET_STEP(sample, 28, "\n", dest) \
    R3_QUIET_STEP(sample, 32, "\n", dest) R3_QUIET_STEP(sample, 36, "\n", dest) \
    R3_QUIET_STEP(sample, 40, "\n", dest)
#define R3_QUIET_NEXT(sample) \
    sample(44, "\n", " #\nr4 = [r0+-12]\n", " #\nr5 = [r0+-4]\n") \
    " #\n[r2+44] = r7\n" \
    "r1 = r12 - r11 (f) #\nr6 = [r0+-24]\n" \
    "r9 = r9 + r13 (f) #\n[r0+-32] = r1\n" \
    "r7 = r13 + r9 (f) #\nr1 = [r0+-8]\n" \
    "r10 = r4 #\n[r0+-28] = r7\n" \
    "r9 = r5 #\nr4 = [r0+-20]\n" \
    "r0 = r0 + 24\n"
#define R3_LD_H " #\nr5 = [r0+-40]\n"

template<> template<>
inline __attribute__((always_inline)) void ResonatorSvf<24>::ProcessBlock<4>(
    const float* in, Scratch* scratch, float* out, uint32_t quiet,
    uint32_t direct) {
  static_assert(sizeof(Mode) == 24 && kBlockSize == 12, "R3 block layout");
  static_assert(__builtin_offsetof(Scratch, quiet) == 48 && __builtin_offsetof(Scratch, end) == 52,
                "R3 scratch layout");
  scratch->quiet = quiet;
  static_assert(kStoredModes >= kMaxNumModes + 4, "R3 prefetch batch");
  scratch->end = mode_ + kMaxNumModes + 2;
  register Mode* m __asm__("r0") = mode_ + 2;
  register const float* src __asm__("r1") = in;
  register float* tmp __asm__("r2") = scratch->partial;
  register float* dst __asm__("r3") = out;
  register uint32_t mask __asm__("r4") = quiet;
  // The scratch while the first batch writes to the output, then the end.
  register void* limit __asm__("r15") = scratch->end;
  register uint32_t count __asm__("r14") = direct;
  __asm__ volatile(
      "if (r14 == 0) goto .Lresonator_ready\n"
      "r15 = r2\n"
      "r2 = r3\n"
      ".Lresonator_ready:\n"
      "r14 = r14 + 2\n"
      "r8 = r1\n"
      "if (r4 != 0) goto .Lresonator_check\n"
      // One of the four modes is too quiet. Fetch the input again.
      ".Lresonator_loud:\n"
      "r1 = r8\n"
      ".Lresonator_driven:\n"
      "r4 = [r0+-32]\nr5 = [r0+-28]\nr6 = [r0+-36]\n"
      "r8 = r4 #\nr4 = [r0+-44]\n"
      "r9 = r5 #\nr5 = [r0+-40]\n"
      "r10 = r6 #\nr7 = [r1+0]\n"
      R3_DRIVEN_STEPS(R3_DRIVEN_FIRST, R3_LD_G, "r2")
      R3_DRIVEN_NEXT(R3_DRIVEN_FIRST)
      ".Lresonator_driven_middle:\n"
      R3_DRIVEN_STEPS(R3_DRIVEN_MIDDLE, R3_LD_G, "r2")
      R3_DRIVEN_NEXT(R3_DRIVEN_MIDDLE)
      "if (--r14 != 0) goto .Lresonator_driven_middle\n"
      "if (r2 == r3) goto .Lresonator_driven_direct\n"
      R3_DRIVEN_STEPS(R3_DRIVEN_LAST, R3_LD_G, "r3")
      R3_DRIVEN_LAST(44, R3_NO, "\n", " #\nr4 = [r2+48]\n") "\n"
      "r7 = r11 + r12 (f) #\n[r3+44] = r7\n"
      "r9 = r9 + r13 (f) #\n[r0+-32] = r7\n"
      "r7 = r13 + r9 (f)\n"
      "r14 = 2 #\n[r0+-28] = r7\n"
      "r0 = r0 + 24\n"
      "if (r0 == r15) goto .Lresonator_done\n"
      "if (r4 == 0) goto .Lresonator_driven\n"
      // Test the first states of four modes against the mask.
      ".Lresonator_check:\n"
      "r7 = r4 #\nr4 = [r0+-32]\n"
      "r5 = [r0+-8]\n"
      "r8 = r1 #\nr6 = [r0+16]\n"
      "r4 = r4 & r5 #\nr1 = [r0+40]\n"
      ".Lresonator_check_loaded:\n"
      "r4 = r4 & r6\n"
      "r4 = r4 & r1 #\nr5 = [r0+-36]\n"
      "r4 = r4 & r7 #\nr6 = [r0+-28]\n"
      "if (r4 != r7) goto .Lresonator_loud\n"
      "r10 = r5 #\nr1 = [r0+-32]\n"
      "r9 = r6 #\nr4 = [r0+-44]\n"
      "r11 = r11 #\nr6 = [r0+-48]\n"
      R3_QUIET_STEPS(R3_QUIET_FIRST, R3_LD_H, "r2")
      R3_QUIET_NEXT(R3_QUIET_FIRST)
      ".Lresonator_quiet_middle:\n"
      R3_QUIET_STEPS(R3_QUIET_MIDDLE, R3_LD_H, "r2")
      R3_QUIET_NEXT(R3_QUIET_MIDDLE)
      "if (--r14 != 0) goto .Lresonator_quiet_middle\n"
      "if (r2 == r3) goto .Lresonator_quiet_direct\n"
      R3_QUIET_STEPS(R3_QUIET_LAST, R3_LD_H, "r3")
      "r0 = r0 + 24\n"
      R3_QUIET_LAST(44, "\n", " #\nr4 = [r0+-32]\n", " #\nr5 = [r0+-8]\n")
      " #\nr6 = [r0+16]\n"
      "r1 = r12 - r11 (f) #\n[r3+44] = r7\n"
      "r9 = r9 + r13 (f) #\n[r0+-56] = r1\n"
      "r7 = r13 + r9 (f) #\nr1 = [r0+40]\n"
      "r14 = 2 #\n[r0+-52] = r7\n"
      "r4 = r4 & r5 #\nr7 = [r2+48]\n"
      "if (r0 != r15) goto .Lresonator_check_loaded\n"
      "goto .Lresonator_done\n"
      ".Lresonator_quiet_direct:\n"
      "r1 = r8\n"
      ".Lresonator_driven_direct:\n"
      "r2 = r15\n"
      "r14 = 2\n"
      "r4 = [r2+52]\n"
      "r15 = r4 #\nr4 = [r2+48]\n"
      "if (r4 != 0) goto .Lresonator_check\n"
      "goto .Lresonator_driven\n"
      ".Lresonator_done:\n"
      : "+r"(m), "+r"(src), "+r"(tmp), "+r"(mask), "+r"(limit), "+r"(count)
      : "r"(dst)
      : "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r13", "cc",
        "memory");
}
#undef R3_NO
#undef R3_LD_PARTIAL
#undef R3_ST_PARTIAL
#undef R3_LD_G
#undef R3_LD_H
#undef R3_DRIVEN
#undef R3_DRIVEN_FIRST
#undef R3_DRIVEN_MIDDLE
#undef R3_DRIVEN_LAST
#undef R3_DRIVEN_STEP
#undef R3_DRIVEN_STEPS
#undef R3_DRIVEN_NEXT
#undef R3_QUIET
#undef R3_QUIET_FIRST
#undef R3_QUIET_MIDDLE
#undef R3_QUIET_LAST
#undef R3_QUIET_STEP
#undef R3_QUIET_STEPS
#undef R3_QUIET_NEXT
#endif

#if PLAITS_RESONATOR_BLOCK_KERNELS
// Without input the states of a mode turn and shrink. Over twelve samples
// their length keeps at least 2^-10.3 of its value for every q >= 1, and it
// never grows. Suppose one state starts at 2^63 times the largest input x or
// more. Then at each sample either |s2| >= 2^51 |x| or |(r + g) s1| >= 2^25
// |x|. In both cases x - (r + g) s1 - s2 rounds as it does with x = 0.
//
// A mask of the leading exponent bits tests four states with one AND. All
// its bits are set in every number from the given size up to 2.
static inline uint32_t QuietMask(uint32_t input) {
  uint32_t mask = 0x20000000;                 // 2^-63
  if (input > 0x00800000) mask = 0x30000000;  // 2^-31, input up to 2^-94
  if (input > 0x10800000) mask = 0x38000000;  // 2^-15, input up to 2^-78
  if (input > 0x18800000) mask = 0x3c000000;  // 2^-7, input up to 2^-70
  if (input > 0x1c800000) mask = 0;
  return mask;
}

PLAITS_MODAL_SMALL void Resonator::ProcessBlocks(
    float f0,
    float structure,
    float brightness,
    float damping,
    ResonatorSvf<1>* exciter,
    float impulse,
    float* in,
    float* out,
    size_t size,
    const StructureRamp* ramp) {
  // A small pitch or structure change can shift the phase of a long
  // decay. Reuse the coefficients only if all four inputs are unchanged.
  bool update = !coefficient_cache_valid_ || f0 != f0_ ||
      structure != structure_ || brightness != brightness_ ||
      damping != damping_;
  const float q = DampingQ(damping);
  ResonatorSvf<24>::Scratch scratch;
  float* const end = out + size;
#pragma clang loop unroll(disable)
  for (;;) {
    if (update) SetCoefficients(f0, structure, brightness, damping, q);
    if (!exciter) break;
    // The two states bound every output that follows the click.
    uint32_t bound = exciter->ProcessClick(impulse, in);
    if (impulse != 0.0f) bound = 0x7f000000;
    impulse = 0.0f;
    // Keep one copy of the loop and its kernels.
    __asm__("" : "+r"(impulse), "+r"(exciter));
    // The first batch may replace the contents of the output unless all its
    // products can be negative zero. That takes a first mode at rest.
    const uint32_t s1 = Bits(mode_filters_.mode_[0].state_1) & 0x7fffffff;
    uint32_t direct = s1 >= 0x21800000 && s1 >= bound + 0x08800000;
    if (!direct) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) out[i] = 0.0f;
    }
    __asm__("" : "+r"(direct));
    mode_filters_.ProcessBlock<kModeBatchSize>(
        in, &scratch, out, QuietMask(bound), direct);
    in += kBlockSize;
    out += kBlockSize;
    if (out == end) return;
    update = false;
    if (ramp) {
      const float next = ramp->Next();
      update = structure != next;
      structure = next;
      // A settled ramp gives the same value from now on.
      if (!update) ramp = nullptr;
    }
  }
  // Uneven requests and overlapping outputs, with the input ready.
  while (out < end) {
    const size_t n = min(kBlockSize, static_cast<size_t>(end - out));
    mode_filters_.ProcessShort<kModeBatchSize>(in, scratch.partial, out, n);
    in += n;
    out += n;
  }
}

#else
void Resonator::Process(
    float f0,
    float structure,
    float brightness,
    float damping,
    const float* in,
    float* out,
    size_t size,
    const StructureRamp* ramp) {
  // A small pitch or structure change can shift the phase of a long
  // decay. Reuse the coefficients only if all four inputs are unchanged.
  if (!coefficient_cache_valid_ || f0 != f0_ || structure != structure_ ||
      brightness != brightness_ || damping != damping_) {
    SetCoefficients(f0, structure, brightness, damping, DampingQ(damping));
  }
  // Accumulate four modes at a time, in the original order.
  float input_copy[kMaxBlockSize];
  if (in == out && size <= kMaxBlockSize) {
    copy(in, in + size, input_copy);
    in = input_copy;
  }
  const size_t block = ramp ? kBlockSize : size;
  for (size_t pos = 0; pos < size; pos += block) {
    if (pos) {
      SetCoefficients(
          f0, ramp->Next(), brightness, damping, DampingQ(damping));
    }
    for (int i = 0; i + kModeBatchSize <= resolution_; i += kModeBatchSize) {
      mode_filters_.Process<FILTER_MODE_BAND_PASS, true, kModeBatchSize>(
          i, in + pos, out + pos, block);
    }
  }
}
#endif

void Resonator::SetCoefficients(
    float f0, float structure, float brightness, float damping, float q) {
  f0_ = f0;
  structure_ = structure;
  brightness_ = brightness;
  damping_ = damping;
  coefficient_cache_valid_ = true;

  float stiffness = Interpolate(lut_stiffness, structure, 64.0f);
  f0 *= NthHarmonicCompensation(3, stiffness);

  float harmonic = f0;
  float stretch_factor = 1.0f;
  brightness *= 1.0f - structure * 0.3f;
  brightness *= 1.0f - damping * 0.3f;
  float q_loss = brightness * (2.0f - brightness) * 0.85f + 0.15f;

  // A positive multiplier preserves the stiffness sign.
  const float stiffness_decay = stiffness < 0.0f ? 0.93f : 0.98f;
#if PLAITS_RESONATOR_BLOCK_KERNELS && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static_assert(sizeof(mode_filters_.mode_[0]) == 24, "R3 mode stride");
  static_assert(kMaxNumModes % 4 == 0, "R3 mode count");
  // Same coefficients as OnePole::tan<FREQUENCY_FAST>, in load order.
  static const float kConstants[] = {
    0.499f, 1.823e-01f * M_PI_POW_5, 3.260e-01f * M_PI_POW_3, M_PI_F
  };
  const float* amplitude = mode_amplitude_;
  auto* m = mode_filters_.mode_ + 2;
  int n = kMaxNumModes / 4;
  // Four running quantities stay live across modes. Fill the free memory
  // slots with the polynomial constants, amplitudes and four results.
  // The frequency is a positive normal number, so integers can compare it
  // and double it.
#define PLAITS_SET_MODE(g, r_plus_g, h, gain) \
      "r4 = %[harmonic] * %[stretch] (f) #\nr5 = [%[k]+0]\n" \
      "%[harmonic] = %[harmonic] + %[f0] (f) #\nr6 = [%[amp]++=4]\n" \
      "r4 = smin(r4, r5) #\nr5 = [%[k]+4]\n" \
      "r7 = r4 + 8388608\n" \
      "r7 = %[one] - r7 (f)\n" \
      "r6 = r6 * r7 (f)\n" \
      "r7 = r4 * r4 (f) #\n[%[m]+" #gain "] = r6\n" \
      "r6 = r7 * r5 (f) #\nr5 = [%[k]+8]\n" \
      "%[stretch] = %[stretch] + %[stiff] (f)\n" \
      "r6 = r5 + r6 (f) #\nr5 = [%[k]+12]\n" \
      "r6 = r7 * r6 (f)\n" \
      "r7 = r4 * %[q] (f)\n" \
      "r6 = r5 + r6 (f)\n" \
      "r5 = r4 * r6 (f)\n" \
      "r7 = r7 + %[one] (f)\n" \
      "r6 = %[one] / r7 (f) #\n[%[m]+" #g "] = r5\n" \
      "r4 = r6 + r5 (f)\n" \
      "r6 = r6 * r5 (f) #\n[%[m]+" #r_plus_g "] = r4\n" \
      "r4 = r5 * r5 (f)\n" \
      "r6 = %[one] + r6 (f)\n" \
      "r6 = r6 + r4 (f)\n" \
      "r7 = %[one] / r6 (f)\n" \
      "%[q] = %[q] * %[loss] (f) #\n[%[m]+" #h "] = r7\n" \
      "%[stiff] = %[stiff] * %[decay] (f)\n"
  __asm__ volatile(
      ".Lmodes%=:\n"
      PLAITS_SET_MODE(-48, -44, -40, -36)
      PLAITS_SET_MODE(-24, -20, -16, -12)
      PLAITS_SET_MODE(0, 4, 8, 12)
      PLAITS_SET_MODE(24, 28, 32, 36)
      "%[m] += 96\n"
      "if (--%[n] != 0) goto .Lmodes%=\n"
      : [amp] "+&w"(amplitude), [m] "+&w"(m), [n] "+&r"(n),
        [harmonic] "+&r"(harmonic), [stretch] "+&r"(stretch_factor),
        [stiff] "+&r"(stiffness), [q] "+&r"(q)
      : [k] "w"(kConstants), [loss] "r"(q_loss), [f0] "r"(f0),
        [decay] "r"(stiffness_decay), [one] "r"(1.0f)
      : "r4", "r5", "r6", "r7", "memory", "cc");
#undef PLAITS_SET_MODE
#else
#if PLAITS_RESONATOR_BLOCK_KERNELS
#pragma clang loop unroll_count(8)
#endif
  for (int i = 0; i < resolution_; ++i) {
    const float frequency = FiniteMin(harmonic * stretch_factor, 0.499f);
    mode_filters_.Set(
        i, frequency, 1.0f + frequency * q,
        mode_amplitude_[i] * (1.0f - frequency * 2.0f));
    stretch_factor += stiffness;
    stiffness *= stiffness_decay;
    harmonic += f0;
    q *= q_loss;
  }
#endif
}

}  // namespace plaits
