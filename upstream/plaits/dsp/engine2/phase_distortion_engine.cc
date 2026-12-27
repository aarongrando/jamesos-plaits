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
// Phase distortion and phase modulation with an asymmetric triangle as the
// modulator.

#include "plaits/dsp/engine2/phase_distortion_engine.h"

#include <algorithm>

#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
static_assert(FM1_PLAITS_SINE_PAIRS, "the loops read the paired sine table");

// Scheduled loops for R3, generated: each memory access shares an issue slot
// with arithmetic. One frame reads two phases. ma and xa already hold the
// phases of the next read, so that the last store pairs as well.
struct PhaseSlopeConstants {
  const float* end;
  const float* sine;
  float mf;
  float step;
  float half;
  float one;
  float skew;
  float amount;
  float quarter;
  float slope;
  uint32_t unit;
};

static __attribute__((always_inline)) inline void R3_pd10(
    const void* constants,
    float& ma,
    float& mb,
    float& xa,
    float& xb,
    float& sample,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r9 __asm__("r9") = ma;
  register float r13 __asm__("r13") = mb;
  register float r12 __asm__("r12") = xa;
  register float r10 __asm__("r10") = xb;
  register float r8 __asm__("r8") = sample;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      ".Lpd10_loop%=:\n"
      "r10 = r9 * r9 (f) #\n"
      "r2 = [r0+20]\n"
      "r10 = r10 * r10 (f) #\n"
      "r4 = [r0+20]\n"
      "r13 = r2 - r9 (f)\n"
      "r11 = r10 - r9 (f) #\n"
      "r2 = [r0+16]\n"
      "r10 = r13 * r9 (f)\n"
      "r13 = r2 - r10 (f) #\n"
      "r3 = [r0+36]\n"
      "r14 = r10 * r13 (f) #\n"
      "r2 = [r0+8]\n"
      "r10 = r12 * r3 (f) #\n"
      "r5 = [r0+16]\n"
      "r13 = r9 + r2 (f) #\n"
      "r2 = [r0+24]\n"
      "r15 = r13 * r13 (f) #\n"
      "r3 = [r0+28]\n"
      "r6 = r11 * r2 (f) #\n"
      "r2 = [r0+4]\n"
      "r11 = r4 - r13 (f)\n"
      "r15 = r15 * r15 (f) #\n"
      "r4 = [r0+28]\n"
      "r8 = r8 * r14 (f)\n"
      "r9 = r9 + r6 (f)\n"
      "r8 = r8 * r4 (f) #\n"
      "r6 = [r0+40]\n"
      "r8 = r9 + r8 (f)\n"
      "r15 = r15 - r13 (f) #\n"
      "r4 = [r0+40]\n"
      "r9 = r11 * r13 (f) #\n"
      "r7 = [r0+24]\n"
      "r14 = r5 - r9 (f)\n"
      "r11 = r15 * r7 (f)\n"
      "r11 = r13 + r11 (f)\n"
      "r9 = r9 * r14 (f) #\n"
      "r5 = [r0+32]\n"
      "r9 = r10 * r9 (f)\n"
      "r9 = r9 * r3 (f)\n"
      "r9 = r11 + r9 (f)\n"
      "r8 = r8 + r5 (f) #\n"
      "r5 = [r0+32]\n"
      "r8 = r8 + r6 #\n"
      "r3 = [r0+36]\n"
      "r9 = r9 + r5 (f)\n"
      "r8 = ftoi(r8) (trunc)\n"
      "r9 = r9 + r4\n"
      "r10 = ftoi(r9) (trunc)\n"
      "r11_r10 <<= 14\n"
      "r2 <= insert(r11, p:3, l:9) #\n"
      "r4 = [r0+4]\n"
      "r9_r8 <<= 14\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r2+0]\n"
      "r8 = utof(r8) #\n"
      "r6 = [r2+4]\n"
      "r9 = utof(r10) #\n"
      "r2 = [r0+12]\n"
      "r9 = r9 * r6 (f) #\n"
      "r6 = [r4+4]\n"
      "r9 = r5 + r9 (f) #\n"
      "r5 = [r4+0]\n"
      "r8 = r8 * r6 (f) #\n"
      "r4 = [r0+8]\n"
      "r8 = r5 + r8 (f) #\n"
      "r6 = [r0+12]\n"
      "r9 = r8 + r9 (f) #\n"
      "r5 = [r0+0]\n"
      "r10 = r12 + r6 (f) #\n"
      "r6 = [r0+16]\n"
      "r8 = r10 * r3 (f)\n"
      "r3 = r9 * r6 (f)\n"
      "r9 = r13 + r4 (f) #\n"
      "[r1++=4] = r3\n"
      "r12 = r10 + r2 (f)\n"
      "if (r1 == r5) goto .Lpd10_done%=\n"
      "r10 = r9 * r9 (f) #\n"
      "r2 = [r0+20]\n"
      "r10 = r10 * r10 (f) #\n"
      "r4 = [r0+20]\n"
      "r13 = r2 - r9 (f)\n"
      "r11 = r10 - r9 (f) #\n"
      "r2 = [r0+16]\n"
      "r10 = r13 * r9 (f)\n"
      "r13 = r2 - r10 (f) #\n"
      "r3 = [r0+36]\n"
      "r14 = r10 * r13 (f) #\n"
      "r2 = [r0+8]\n"
      "r10 = r12 * r3 (f) #\n"
      "r5 = [r0+16]\n"
      "r13 = r9 + r2 (f) #\n"
      "r2 = [r0+24]\n"
      "r15 = r13 * r13 (f) #\n"
      "r3 = [r0+28]\n"
      "r6 = r11 * r2 (f) #\n"
      "r2 = [r0+4]\n"
      "r11 = r4 - r13 (f)\n"
      "r15 = r15 * r15 (f) #\n"
      "r4 = [r0+28]\n"
      "r8 = r8 * r14 (f)\n"
      "r9 = r9 + r6 (f)\n"
      "r8 = r8 * r4 (f) #\n"
      "r6 = [r0+40]\n"
      "r8 = r9 + r8 (f)\n"
      "r15 = r15 - r13 (f) #\n"
      "r4 = [r0+40]\n"
      "r9 = r11 * r13 (f) #\n"
      "r7 = [r0+24]\n"
      "r14 = r5 - r9 (f)\n"
      "r11 = r15 * r7 (f)\n"
      "r11 = r13 + r11 (f)\n"
      "r9 = r9 * r14 (f) #\n"
      "r5 = [r0+32]\n"
      "r9 = r10 * r9 (f)\n"
      "r9 = r9 * r3 (f)\n"
      "r9 = r11 + r9 (f)\n"
      "r8 = r8 + r5 (f) #\n"
      "r5 = [r0+32]\n"
      "r8 = r8 + r6 #\n"
      "r3 = [r0+36]\n"
      "r9 = r9 + r5 (f)\n"
      "r8 = ftoi(r8) (trunc)\n"
      "r9 = r9 + r4\n"
      "r10 = ftoi(r9) (trunc)\n"
      "r11_r10 <<= 14\n"
      "r2 <= insert(r11, p:3, l:9) #\n"
      "r4 = [r0+4]\n"
      "r9_r8 <<= 14\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r2+0]\n"
      "r8 = utof(r8) #\n"
      "r6 = [r2+4]\n"
      "r9 = utof(r10) #\n"
      "r2 = [r0+12]\n"
      "r9 = r9 * r6 (f) #\n"
      "r6 = [r4+4]\n"
      "r9 = r5 + r9 (f) #\n"
      "r5 = [r4+0]\n"
      "r8 = r8 * r6 (f) #\n"
      "r4 = [r0+8]\n"
      "r8 = r5 + r8 (f) #\n"
      "r6 = [r0+12]\n"
      "r9 = r8 + r9 (f) #\n"
      "r5 = [r0+0]\n"
      "r10 = r12 + r6 (f) #\n"
      "r6 = [r0+16]\n"
      "r8 = r10 * r3 (f)\n"
      "r3 = r9 * r6 (f)\n"
      "r9 = r13 + r4 (f) #\n"
      "[r1++=4] = r3\n"
      "r12 = r10 + r2 (f)\n"
      "if (r1 != r5) goto .Lpd10_loop%=\n"
      ".Lpd10_done%=:\n"
      : "+r"(r9), "+r"(r13), "+r"(r12), "+r"(r10), "+r"(r8), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r4", "r5", "r6", "r7", "r11", "r14", "r15", "cc", "memory");
  ma = r9;
  mb = r13;
  xa = r12;
  xb = r10;
  sample = r8;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_pd11(
    const void* constants,
    float& ma,
    float& mb,
    float& xa,
    float& xb,
    float& sample,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r11 __asm__("r11") = ma;
  register float r12 __asm__("r12") = mb;
  register float r10 __asm__("r10") = xa;
  register float r8 __asm__("r8") = xb;
  register float r9 __asm__("r9") = sample;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      ".Lpd11_loop%=:\n"
      "r8 = r11 * r11 (f) #\n"
      "r2 = [r0+24]\n"
      "r8 = r8 * r8 (f) #\n"
      "r4 = [r0+8]\n"
      "r8 = r8 - r11 (f) #\n"
      "r3 = [r0+20]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r0+20]\n"
      "r8 = r11 + r8 (f) #\n"
      "r5 = [r0+20]\n"
      "r12 = r2 - r11 (f) #\n"
      "r2 = [r0+16]\n"
      "r13 = r12 * r11 (f) #\n"
      "r6 = [r0+8]\n"
      "r14 = r2 - r13 (f)\n"
      "r12 = r11 + r6 (f) #\n"
      "r6 = [r0+36]\n"
      "r11 = r12 * r12 (f) #\n"
      "r2 = [r0+4]\n"
      "r7 = r11 * r11 (f)\n"
      "r15 = r10 * r6 (f)\n"
      "r11 = r12 + r4 (f) #\n"
      "r6 = [r0+16]\n"
      "r5 = r5 - r12 (f)\n"
      "r7 = r7 - r12 (f)\n"
      "r13 = r13 * r14 (f)\n"
      "r9 = r9 * r13 (f) #\n"
      "r4 = [r0+4]\n"
      "r13 = r3 - r15 (f)\n"
      "r14 = r5 * r12 (f) #\n"
      "r3 = [r0+24]\n"
      "r6 = r6 - r14 (f) #\n"
      "r5 = [r0+32]\n"
      "r15 = r7 * r3 (f)\n"
      "r14 = r14 * r6 (f) #\n"
      "r7 = [r0+28]\n"
      "r13 = r13 * r14 (f) #\n"
      "r6 = [r0+40]\n"
      "r14 = r12 + r15 (f) #\n"
      "r3 = [r0+36]\n"
      "r13 = r13 * r7 (f) #\n"
      "r7 = [r0+28]\n"
      "r14 = r14 + r13 (f)\n"
      "r9 = r9 * r7 (f)\n"
      "r13 = r8 + r9 (f)\n"
      "r8 = r14 + r5 (f)\n"
      "r8 = r8 + r6\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r5 = [r0+32]\n"
      "r9_r8 <<= 14\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+40]\n"
      "r9 = utof(r8)\n"
      "r8 = r13 + r5 (f) #\n"
      "r5 = [r0+20]\n"
      "r8 = r8 + r6 #\n"
      "r7 = [r4+4]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+12]\n"
      "r14 = r9 * r7 (f) #\n"
      "r4 = [r4+0]\n"
      "r9_r8 <<= 14\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+12]\n"
      "r13 = utof(r8)\n"
      "r9 = r4 + r14 (f)\n"
      "r8 = r10 + r7 (f) #\n"
      "r4 = [r2+4]\n"
      "r10 = r8 + r6 (f) #\n"
      "r2 = [r2+0]\n"
      "r13 = r13 * r4 (f) #\n"
      "r4 = [r0+16]\n"
      "r13 = r2 + r13 (f) #\n"
      "r2 = [r0+0]\n"
      "r9 = r13 + r9 (f)\n"
      "r4 = r9 * r4 (f)\n"
      "r9 = r8 * r3 (f) #\n"
      "[r1++=4] = r4\n"
      "r9 = r5 - r9 (f)\n"
      "if (r1 == r2) goto .Lpd11_done%=\n"
      "r8 = r11 * r11 (f) #\n"
      "r2 = [r0+24]\n"
      "r8 = r8 * r8 (f) #\n"
      "r4 = [r0+8]\n"
      "r8 = r8 - r11 (f) #\n"
      "r3 = [r0+20]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r0+20]\n"
      "r8 = r11 + r8 (f) #\n"
      "r5 = [r0+20]\n"
      "r12 = r2 - r11 (f) #\n"
      "r2 = [r0+16]\n"
      "r13 = r12 * r11 (f) #\n"
      "r6 = [r0+8]\n"
      "r14 = r2 - r13 (f)\n"
      "r12 = r11 + r6 (f) #\n"
      "r6 = [r0+36]\n"
      "r11 = r12 * r12 (f) #\n"
      "r2 = [r0+4]\n"
      "r7 = r11 * r11 (f)\n"
      "r15 = r10 * r6 (f)\n"
      "r11 = r12 + r4 (f) #\n"
      "r6 = [r0+16]\n"
      "r5 = r5 - r12 (f)\n"
      "r7 = r7 - r12 (f)\n"
      "r13 = r13 * r14 (f)\n"
      "r9 = r9 * r13 (f) #\n"
      "r4 = [r0+4]\n"
      "r13 = r3 - r15 (f)\n"
      "r14 = r5 * r12 (f) #\n"
      "r3 = [r0+24]\n"
      "r6 = r6 - r14 (f) #\n"
      "r5 = [r0+32]\n"
      "r15 = r7 * r3 (f)\n"
      "r14 = r14 * r6 (f) #\n"
      "r7 = [r0+28]\n"
      "r13 = r13 * r14 (f) #\n"
      "r6 = [r0+40]\n"
      "r14 = r12 + r15 (f) #\n"
      "r3 = [r0+36]\n"
      "r13 = r13 * r7 (f) #\n"
      "r7 = [r0+28]\n"
      "r14 = r14 + r13 (f)\n"
      "r9 = r9 * r7 (f)\n"
      "r13 = r8 + r9 (f)\n"
      "r8 = r14 + r5 (f)\n"
      "r8 = r8 + r6\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r5 = [r0+32]\n"
      "r9_r8 <<= 14\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+40]\n"
      "r9 = utof(r8)\n"
      "r8 = r13 + r5 (f) #\n"
      "r5 = [r0+20]\n"
      "r8 = r8 + r6 #\n"
      "r7 = [r4+4]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+12]\n"
      "r14 = r9 * r7 (f) #\n"
      "r4 = [r4+0]\n"
      "r9_r8 <<= 14\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+12]\n"
      "r13 = utof(r8)\n"
      "r9 = r4 + r14 (f)\n"
      "r8 = r10 + r7 (f) #\n"
      "r4 = [r2+4]\n"
      "r10 = r8 + r6 (f) #\n"
      "r2 = [r2+0]\n"
      "r13 = r13 * r4 (f) #\n"
      "r4 = [r0+16]\n"
      "r13 = r2 + r13 (f) #\n"
      "r2 = [r0+0]\n"
      "r9 = r13 + r9 (f)\n"
      "r4 = r9 * r4 (f)\n"
      "r9 = r8 * r3 (f) #\n"
      "[r1++=4] = r4\n"
      "r9 = r5 - r9 (f)\n"
      "if (r1 != r2) goto .Lpd11_loop%=\n"
      ".Lpd11_done%=:\n"
      : "+r"(r11), "+r"(r12), "+r"(r10), "+r"(r8), "+r"(r9), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r4", "r5", "r6", "r7", "r13", "r14", "r15", "cc", "memory");
  ma = r11;
  mb = r12;
  xa = r10;
  xb = r8;
  sample = r9;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_pd00(
    const void* constants,
    float& ma,
    float& mb,
    float& xa,
    float& xb,
    float& sample,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r9 __asm__("r9") = ma;
  register float r10 __asm__("r10") = mb;
  register float r11 __asm__("r11") = xa;
  register float r12 __asm__("r12") = xb;
  register float r8 __asm__("r8") = sample;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      ".Lpd00_loop%=:\n"
      "r2 = [r0+28]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r0+32]\n"
      "r8 = r9 + r8 (f) #\n"
      "r3 = [r0+36]\n"
      "r8 = r8 + r2 (f) #\n"
      "r2 = [r0+8]\n"
      "r12 = r11 * r3 (f) #\n"
      "r4 = [r0+28]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r3 = [r0+32]\n"
      "r10 = r9 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r12 = r12 * r4 (f)\n"
      "r9_r8 <<= 14\n"
      "r13 = utof(r8)\n"
      "r8 = r10 + r12 (f) #\n"
      "r4 = [r0+4]\n"
      "r8 = r8 + r3 (f) #\n"
      "r3 = [r0+12]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+36]\n"
      "r12 = r11 + r3 (f)\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+4]\n"
      "r9_r8 <<= 14\n"
      "r6 <= insert(r9, p:3, l:9) #\n"
      "r3 = [r0+16]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r4+4]\n"
      "r8 = r12 * r5 (f) #\n"
      "r5 = [r4+0]\n"
      "r11 = r13 * r7 (f) #\n"
      "r4 = [r6+4]\n"
      "r11 = r5 + r11 (f) #\n"
      "r5 = [r6+0]\n"
      "r9 = r9 * r4 (f)\n"
      "r9 = r5 + r9 (f)\n"
      "r9 = r11 + r9 (f) #\n"
      "r4 = [r0+12]\n"
      "r5 = r9 * r3 (f) #\n"
      "r3 = [r0+8]\n"
      "r11 = r12 + r4 (f) #\n"
      "[r1++=4] = r5\n"
      "r9 = r10 + r3 (f)\n"
      "if (r1 == r2) goto .Lpd00_done%=\n"
      "r2 = [r0+28]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r0+32]\n"
      "r8 = r9 + r8 (f) #\n"
      "r3 = [r0+36]\n"
      "r8 = r8 + r2 (f) #\n"
      "r2 = [r0+8]\n"
      "r12 = r11 * r3 (f) #\n"
      "r4 = [r0+28]\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r3 = [r0+32]\n"
      "r10 = r9 + r2 (f) #\n"
      "r2 = [r0+0]\n"
      "r12 = r12 * r4 (f)\n"
      "r9_r8 <<= 14\n"
      "r13 = utof(r8)\n"
      "r8 = r10 + r12 (f) #\n"
      "r4 = [r0+4]\n"
      "r8 = r8 + r3 (f) #\n"
      "r3 = [r0+12]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+36]\n"
      "r12 = r11 + r3 (f)\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r6 = [r0+4]\n"
      "r9_r8 <<= 14\n"
      "r6 <= insert(r9, p:3, l:9) #\n"
      "r3 = [r0+16]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r4+4]\n"
      "r8 = r12 * r5 (f) #\n"
      "r5 = [r4+0]\n"
      "r11 = r13 * r7 (f) #\n"
      "r4 = [r6+4]\n"
      "r11 = r5 + r11 (f) #\n"
      "r5 = [r6+0]\n"
      "r9 = r9 * r4 (f)\n"
      "r9 = r5 + r9 (f)\n"
      "r9 = r11 + r9 (f) #\n"
      "r4 = [r0+12]\n"
      "r5 = r9 * r3 (f) #\n"
      "r3 = [r0+8]\n"
      "r11 = r12 + r4 (f) #\n"
      "[r1++=4] = r5\n"
      "r9 = r10 + r3 (f)\n"
      "if (r1 != r2) goto .Lpd00_loop%=\n"
      ".Lpd00_done%=:\n"
      : "+r"(r9), "+r"(r10), "+r"(r11), "+r"(r12), "+r"(r8), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r4", "r5", "r6", "r7", "r13", "r14", "r15", "cc", "memory");
  ma = r9;
  mb = r10;
  xa = r11;
  xb = r12;
  sample = r8;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_pd01(
    const void* constants,
    float& ma,
    float& mb,
    float& xa,
    float& xb,
    float& sample,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r9 __asm__("r9") = ma;
  register float r10 __asm__("r10") = mb;
  register float r8 __asm__("r8") = xa;
  register float r11 __asm__("r11") = xb;
  register float r12 __asm__("r12") = sample;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      ".Lpd01_loop%=:\n"
      "r2 = [r0+28]\n"
      "r10 = r12 * r2 (f) #\n"
      "r3 = [r0+32]\n"
      "r10 = r9 + r10 (f) #\n"
      "r2 = [r0+36]\n"
      "r13 = r10 + r3 (f) #\n"
      "r3 = [r0+8]\n"
      "r12 = r8 * r2 (f) #\n"
      "r2 = [r0+12]\n"
      "r10 = r9 + r3 (f) #\n"
      "r5 = [r0+28]\n"
      "r11 = r8 + r2 (f) #\n"
      "r4 = [r0+4]\n"
      "r8 = ftoi(r13) (trunc) #\n"
      "r2 = [r0+20]\n"
      "r9_r8 <<= 14\n"
      "r12 = r2 - r12 (f) #\n"
      "r3 = [r0+4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+32]\n"
      "r13 = utof(r8) #\n"
      "r2 = [r0+0]\n"
      "r8 = r12 * r5 (f) #\n"
      "r7 = [r0+36]\n"
      "r8 = r10 + r8 (f) #\n"
      "r5 = [r0+12]\n"
      "r8 = r8 + r6 (f) #\n"
      "r6 = [r4+4]\n"
      "r12 = r11 * r7 (f)\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r7 = [r4+0]\n"
      "r9_r8 <<= 14\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r0+16]\n"
      "r9 = utof(r8)\n"
      "r8 = r11 + r5 (f)\n"
      "r13 = r13 * r6 (f) #\n"
      "r5 = [r3+4]\n"
      "r13 = r7 + r13 (f) #\n"
      "r6 = [r3+0]\n"
      "r9 = r9 * r5 (f) #\n"
      "r3 = [r0+20]\n"
      "r9 = r6 + r9 (f)\n"
      "r9 = r13 + r9 (f) #\n"
      "r5 = [r0+8]\n"
      "r4 = r9 * r4 (f)\n"
      "r12 = r3 - r12 (f) #\n"
      "[r1++=4] = r4\n"
      "r9 = r10 + r5 (f)\n"
      "if (r1 == r2) goto .Lpd01_done%=\n"
      "r2 = [r0+28]\n"
      "r10 = r12 * r2 (f) #\n"
      "r3 = [r0+32]\n"
      "r10 = r9 + r10 (f) #\n"
      "r2 = [r0+36]\n"
      "r13 = r10 + r3 (f) #\n"
      "r3 = [r0+8]\n"
      "r12 = r8 * r2 (f) #\n"
      "r2 = [r0+12]\n"
      "r10 = r9 + r3 (f) #\n"
      "r5 = [r0+28]\n"
      "r11 = r8 + r2 (f) #\n"
      "r4 = [r0+4]\n"
      "r8 = ftoi(r13) (trunc) #\n"
      "r2 = [r0+20]\n"
      "r9_r8 <<= 14\n"
      "r12 = r2 - r12 (f) #\n"
      "r3 = [r0+4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+32]\n"
      "r13 = utof(r8) #\n"
      "r2 = [r0+0]\n"
      "r8 = r12 * r5 (f) #\n"
      "r7 = [r0+36]\n"
      "r8 = r10 + r8 (f) #\n"
      "r5 = [r0+12]\n"
      "r8 = r8 + r6 (f) #\n"
      "r6 = [r4+4]\n"
      "r12 = r11 * r7 (f)\n"
      "r8 = ftoi(r8) (trunc) #\n"
      "r7 = [r4+0]\n"
      "r9_r8 <<= 14\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r0+16]\n"
      "r9 = utof(r8)\n"
      "r8 = r11 + r5 (f)\n"
      "r13 = r13 * r6 (f) #\n"
      "r5 = [r3+4]\n"
      "r13 = r7 + r13 (f) #\n"
      "r6 = [r3+0]\n"
      "r9 = r9 * r5 (f) #\n"
      "r3 = [r0+20]\n"
      "r9 = r6 + r9 (f)\n"
      "r9 = r13 + r9 (f) #\n"
      "r5 = [r0+8]\n"
      "r4 = r9 * r4 (f)\n"
      "r12 = r3 - r12 (f) #\n"
      "[r1++=4] = r4\n"
      "r9 = r10 + r5 (f)\n"
      "if (r1 != r2) goto .Lpd01_loop%=\n"
      ".Lpd01_done%=:\n"
      : "+r"(r9), "+r"(r10), "+r"(r8), "+r"(r11), "+r"(r12), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r4", "r5", "r6", "r7", "r13", "r14", "r15", "cc", "memory");
  ma = r9;
  mb = r10;
  xa = r8;
  xb = r11;
  sample = r12;
  out = r1;
}

template<bool enable_sync, bool falling>
void VariableShapeOscillator::RenderPhaseSlope(
    float slope, float* out, size_t frames) {
#pragma clang fp reassociate(off)
  const float width = pw_;
  // With sync the master phase also shapes the window: keep it in cycles.
  const float units = enable_sync ? 1.0f : 134217728.0f;
  const float mf = master_frequency_ * units;
  float mb = master_phase_ * units;
  float sample = next_sample_;
  // Step from one increment before the first phase of the run.
  float step = slave_frequency_;
  float xb = slave_phase_;
  if (falling) {
    const float first = RoundedSum(xb, step);
    step = RoundedSum(first, step) - first;
    xb = (first - width) - step;
  }
  // w * (2 - w) with w = 4 * v is 16 * v * (0.5 - v). The unit scales the
  // finished phase by 2^27 in its exponent.
  const PhaseSlopeConstants k = {
    out + frames, fm1_sine_pairs, mf, step, 0.5f, 1.0f,
    __builtin_fabsf(width - 0.5f) * 2.0f,
    phase_modulation_ * (enable_sync ? 16.0f : units), 0.25f * units, slope,
    27u << 23
  };
  float ma = mb + mf;
  float xa = xb + step;
  if (enable_sync) {
    if (falling) {
      R3_pd11(&k, ma, mb, xa, xb, sample, out);
    } else {
      R3_pd10(&k, ma, mb, xa, xb, sample, out);
    }
  } else if (falling) {
    R3_pd01(&k, ma, mb, xa, xb, sample, out);
  } else {
    R3_pd00(&k, ma, mb, xa, xb, sample, out);
  }
  master_phase_ = enable_sync ? mb : mb * (1.0f / units);
  slave_phase_ = falling ? width + xb : xb;
  next_sample_ = sample;
}
#endif

PLAITS_COLD_INIT_ATTR void PhaseDistortionEngine::Init(BufferAllocator* allocator) {
  steady = true;
  modulator_.Init();
  shaper_.Init();
  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize * 2);
}

PLAITS_COLD_INIT_ATTR void PhaseDistortionEngine::Reset() {
  
}

// One output: a sine read a quarter cycle ahead at twice the sample rate.
// A BLEP correction can leave a negative phase, which wraps in the word.
template<bool enable_sync>
static __attribute__((always_inline)) inline void RenderOutput(
    VariableShapeOscillator* oscillator, float f0, float modulator_f,
    float pw, float amount, float* phase, float* out, size_t size) {
  if (oscillator->TryPhaseDistortionHeld<enable_sync>(
          f0, modulator_f, pw, amount, out, size)) {
    return;
  }
  oscillator->RenderPhaseDistortion<enable_sync, true>(
      f0, modulator_f, pw, amount, phase, 2 * size);
  for (size_t i = 0; i < size; ++i) {
    out[i] = 0.5f * (VariableShapeOscillator::ReadPhase(phase[0]) +
                    VariableShapeOscillator::ReadPhase(phase[1]));
    phase += 2;
  }
}

void PhaseDistortionEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const float f0 = 0.5f * NoteToFrequency(parameters.note);
  const float modulator_f = min(0.25f, f0 * SemitonesToRatio(Interpolate(
      lut_fm_frequency_quantizer,
      parameters.harmonics,
      128.0f)));
  const float pw = 0.5f + parameters.morph * 0.49f;
  const float amount = 8.0f * parameters.timbre * parameters.timbre * \
      (1.0f - modulator_f * 3.8f);
  
  RenderOutput<true>(
      &shaper_, f0, modulator_f, pw, amount, temp_buffer_, out, size);
  RenderOutput<false>(
      &modulator_, f0, modulator_f, pw, amount, temp_buffer_, aux, size);
}

}  // namespace plaits
