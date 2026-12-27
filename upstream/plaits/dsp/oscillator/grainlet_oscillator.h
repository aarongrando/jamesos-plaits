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
// A phase-distortd single cycle sine * another continuously running sine,
// the whole thing synced to a main oscillator.

#ifndef PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/dsp/oscillator/linear_run.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    FM1_PLAITS_SINE_PAIRS && !FM1_SIX_OP_SINE_SLOPE_TEST
#define PLAITS_GRAINLET_KERNELS 1
#endif

namespace plaits {

#if PLAITS_GRAINLET_KERNELS
// Scheduled loops for R3, generated: each memory access shares an issue slot with arithmetic. The operations and their
// rounding are those of the C++ loops below, except that a sine is read from
// the paired table, and that powers of two move between factors.
//
// They write the sum of the pending pair, then advance the phases and compute
// the next pair. They stop once the output is full, or with the carrier phase
// advanced and the formants not, before a sample that needs more: a carrier
// reset, the breakpoint or the end of the carrier. The formant phases are
// scaled by 2^32. A word then holds all their bits except in the first cell of
// the sine, where the interpolation scales the phase itself.
struct GrainletConstants {
  const float* end;
  float limit;
  float plim;
  float quarter;
  float cell;
  const float* sine;
  float f0;
  float f1;
  float f2;
  float one32;
  float one;
  float half;
  float q75;
  float bp;
  float width;
  float gain;
  float base;
  float bleed;
  float norm;
  float next;
  float other;
  // The loops reach every field with a short load from here.
  const void* origin() const { return &sine; }
};

static __attribute__((always_inline)) inline void R3_grain11(
    const void* constants,
    float& phase,
    float& f,
    float& o,
    float& sum,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r10 __asm__("r10") = phase;
  register float r12 __asm__("r12") = f;
  register float r11 __asm__("r11") = o;
  register float r2 __asm__("r2") = sum;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r5 = [r0+36]\n"
      "r6 = [r0+32]\n"
      "r7 = [r0+4]\n"
      ".Lgrain11_loop%=:\n"
      "r10 = r10 + r7 (f) #\n"
      "[r1++=4] = r2\n"
      "r8 = r10 - r6 (f) #\n"
      "r4 = [r0+24]\n"
      "r8 = r8 / r5 (f) #\n"
      "r3 = [r0+28]\n"
      "r8 = r8 + r4 (f) #\n"
      "r5 = [r0+20]\n"
      "r8 = r8 + r3 (f) #\n"
      "r4 = [r0+0]\n"
      "r9_r8 <<= 18\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+12]\n"
      "r13 = utof(r8) #\n"
      "r3 = [r0+16]\n"
      "iff (r10 >= r5) goto .Lgrain11_exit0%=\n"
      "r11 = r11 + r6 (f) #\n"
      "r2 = [r4+4]\n"
      "iff (r11 >= r3) goto .Lgrain11_o1%=\n"
      ".Lgrain11_b1%=:\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r6 = [r0+8]\n"
      "r9_r8 <<= 9\n"
      "r14 = utof(r8) #\n"
      "r5 = [r0+0]\n"
      "r8 = r13 * r2 (f) #\n"
      "r2 = [r4+0]\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r12 = r12 + r6 (f) #\n"
      "r6 = [r0+-4]\n"
      "r8 = r2 + r8 (f) #\n"
      "r4 = [r0+0]\n"
      "r13 = r8 + r7 (f) #\n"
      "r2 = [r0+52]\n"
      "iff (r12 >= r3) goto .Lgrain11_o2%=\n"
      ".Lgrain11_b2%=:\n"
      "r8 = ftou(r12) (trunc) #\n"
      "r3 = [r5+0]\n"
      "r9_r8 <<= 9\n"
      "r8 = utof(r8) #\n"
      "r5 = [r5+4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+-4]\n"
      "iff (r12 < r6) goto .Lgrain11_o3%=\n"
      ".Lgrain11_b3%=:\n"
      "iff (r11 < r7) goto .Lgrain11_o4%=\n"
      ".Lgrain11_b4%=:\n"
      "r9 = r14 * r5 (f) #\n"
      "r5 = [r4+4]\n"
      "r9 = r3 + r9 (f) #\n"
      "r4 = [r4+0]\n"
      "r8 = r8 * r5 (f) #\n"
      "r3 = [r0+48]\n"
      "r14 = r4 + r8 (f) #\n"
      "r5 = [r0+36]\n"
      "r8 = r9 + r3 (f) #\n"
      "r6 = [r0+32]\n"
      "r9 = r14 + r3 (f) #\n"
      "r3 = [r0+-20]\n"
      "r8 = r13 * r8 (f) #\n"
      "r7 = [r0+4]\n"
      "r9 = r13 * r9 (f)\n"
      "r4 = r9 / r2 (f)\n"
      "r2 = r8 / r2 (f) #\n"
      "[r0+56] = r4\n"
      "r2 = r4 + r2 (f) #\n"
      "[r0+60] = r2\n"
      "if (r1 == r3) goto .Lgrain11_done%=\n"
      "r10 = r10 + r7 (f) #\n"
      "[r1++=4] = r2\n"
      "r8 = r10 - r6 (f) #\n"
      "r4 = [r0+24]\n"
      "r8 = r8 / r5 (f) #\n"
      "r3 = [r0+28]\n"
      "r8 = r8 + r4 (f) #\n"
      "r5 = [r0+20]\n"
      "r8 = r8 + r3 (f) #\n"
      "r4 = [r0+0]\n"
      "r9_r8 <<= 18\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+12]\n"
      "r13 = utof(r8) #\n"
      "r3 = [r0+16]\n"
      "iff (r10 >= r5) goto .Lgrain11_exit0%=\n"
      "r11 = r11 + r6 (f) #\n"
      "r2 = [r4+4]\n"
      "iff (r11 >= r3) goto .Lgrain11_o5%=\n"
      ".Lgrain11_b5%=:\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r6 = [r0+8]\n"
      "r9_r8 <<= 9\n"
      "r14 = utof(r8) #\n"
      "r5 = [r0+0]\n"
      "r8 = r13 * r2 (f) #\n"
      "r2 = [r4+0]\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r12 = r12 + r6 (f) #\n"
      "r6 = [r0+-4]\n"
      "r8 = r2 + r8 (f) #\n"
      "r4 = [r0+0]\n"
      "r13 = r8 + r7 (f) #\n"
      "r2 = [r0+52]\n"
      "iff (r12 >= r3) goto .Lgrain11_o6%=\n"
      ".Lgrain11_b6%=:\n"
      "r8 = ftou(r12) (trunc) #\n"
      "r3 = [r5+0]\n"
      "r9_r8 <<= 9\n"
      "r8 = utof(r8) #\n"
      "r5 = [r5+4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+-4]\n"
      "iff (r12 < r6) goto .Lgrain11_o7%=\n"
      ".Lgrain11_b7%=:\n"
      "iff (r11 < r7) goto .Lgrain11_o8%=\n"
      ".Lgrain11_b8%=:\n"
      "r9 = r14 * r5 (f) #\n"
      "r5 = [r4+4]\n"
      "r9 = r3 + r9 (f) #\n"
      "r4 = [r4+0]\n"
      "r8 = r8 * r5 (f) #\n"
      "r3 = [r0+48]\n"
      "r14 = r4 + r8 (f) #\n"
      "r5 = [r0+36]\n"
      "r8 = r9 + r3 (f) #\n"
      "r6 = [r0+32]\n"
      "r9 = r14 + r3 (f) #\n"
      "r3 = [r0+-20]\n"
      "r8 = r13 * r8 (f) #\n"
      "r7 = [r0+4]\n"
      "r9 = r13 * r9 (f)\n"
      "r4 = r9 / r2 (f)\n"
      "r2 = r8 / r2 (f) #\n"
      "[r0+56] = r4\n"
      "r2 = r4 + r2 (f) #\n"
      "[r0+60] = r2\n"
      "if (r1 != r3) goto .Lgrain11_loop%=\n"
      "goto .Lgrain11_exit0%=\n"
      ".Lgrain11_o1%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lgrain11_b1%=\n"
      ".Lgrain11_o2%=:\n"
      "r12 = r12 - r3 (f)\n"
      "goto .Lgrain11_b2%=\n"
      ".Lgrain11_o3%=:\n"
      "r8 = 0x44000000\n"
      "r8 = r12 * r8 (f)\n"
      "goto .Lgrain11_b3%=\n"
      ".Lgrain11_o4%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r11 * r14 (f)\n"
      "goto .Lgrain11_b4%=\n"
      ".Lgrain11_o5%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lgrain11_b5%=\n"
      ".Lgrain11_o6%=:\n"
      "r12 = r12 - r3 (f)\n"
      "goto .Lgrain11_b6%=\n"
      ".Lgrain11_o7%=:\n"
      "r8 = 0x44000000\n"
      "r8 = r12 * r8 (f)\n"
      "goto .Lgrain11_b7%=\n"
      ".Lgrain11_o8%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r11 * r14 (f)\n"
      "goto .Lgrain11_b8%=\n"
      ".Lgrain11_exit0%=:\n"
      ".Lgrain11_done%=:\n"
      : "+r"(r10), "+r"(r12), "+r"(r11), "+r"(r2), "+r"(r1)
      : "r"(r0)
      : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r13", "r14", "r15", "cc", "memory");
  phase = r10;
  f = r12;
  o = r11;
  sum = r2;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_grain10(
    const void* constants,
    float& phase,
    float& f,
    float& o,
    float& sum,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r10 __asm__("r10") = phase;
  register float r12 __asm__("r12") = f;
  register float r11 __asm__("r11") = o;
  register float r4 __asm__("r4") = sum;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r6 = [r0+32]\n"
      "r5 = [r0+36]\n"
      "r7 = [r0+4]\n"
      ".Lgrain10_loop%=:\n"
      "r10 = r10 + r7 (f) #\n"
      "[r1++=4] = r4\n"
      "r8 = r10 - r6 (f) #\n"
      "r2 = [r0+24]\n"
      "r8 = r8 / r5 (f) #\n"
      "r3 = [r0+28]\n"
      "r8 = r8 + r2 (f) #\n"
      "r2 = [r0+16]\n"
      "r8 = r8 + r3 (f) #\n"
      "r3 = [r0+0]\n"
      "r9_r8 <<= 18\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+20]\n"
      "r8 = utof(r8) #\n"
      "r5 = [r0+12]\n"
      "iff (r10 >= r6) goto .Lgrain10_exit0%=\n"
      "r11 = r11 + r5 (f) #\n"
      "r4 = [r3+4]\n"
      "iff (r11 >= r2) goto .Lgrain10_o1%=\n"
      ".Lgrain10_b1%=:\n"
      "r14 = r8 * r4 (f) #\n"
      "r4 = [r0+0]\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r6 = [r0+8]\n"
      "r9_r8 <<= 9\n"
      "r13 = utof(r8) #\n"
      "r5 = [r0+-4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r12 = r12 + r6 (f) #\n"
      "r3 = [r3+0]\n"
      "iff (r12 >= r2) goto .Lgrain10_o2%=\n"
      ".Lgrain10_b2%=:\n"
      "r15 = r3 + r14 (f) #\n"
      "r3 = [r4+0]\n"
      "r8 = ftou(r12) (trunc) #\n"
      "r6 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r14 = utof(r8) #\n"
      "r2 = [r0+-20]\n"
      "r8 = r15 + r7 (f) #\n"
      "r7 = [r0+-4]\n"
      "r6 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r4+4]\n"
      "iff (r12 < r5) goto .Lgrain10_o3%=\n"
      ".Lgrain10_b3%=:\n"
      "iff (r11 < r7) goto .Lgrain10_o4%=\n"
      ".Lgrain10_b4%=:\n"
      "r9 = r13 * r4 (f) #\n"
      "r4 = [r6+4]\n"
      "r9 = r3 + r9 (f) #\n"
      "r5 = [r6+0]\n"
      "r13 = r14 * r4 (f) #\n"
      "r3 = [r0+-8]\n"
      "r13 = r5 + r13 (f) #\n"
      "r6 = [r0+32]\n"
      "r4 = r8 * r9 (f) #\n"
      "r7 = [r0+4]\n"
      "r5 = r8 * r13 (f) #\n"
      "[r0+60] = r4\n"
      "r8 = r5 + r4 (f) #\n"
      "[r0+56] = r5\n"
      "r4 = r8 * r3 (f) #\n"
      "r5 = [r0+36]\n"
      "if (r1 == r2) goto .Lgrain10_done%=\n"
      "r10 = r10 + r7 (f) #\n"
      "[r1++=4] = r4\n"
      "r8 = r10 - r6 (f) #\n"
      "r2 = [r0+24]\n"
      "r8 = r8 / r5 (f) #\n"
      "r3 = [r0+28]\n"
      "r8 = r8 + r2 (f) #\n"
      "r2 = [r0+16]\n"
      "r8 = r8 + r3 (f) #\n"
      "r3 = [r0+0]\n"
      "r9_r8 <<= 18\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r6 = [r0+20]\n"
      "r8 = utof(r8) #\n"
      "r5 = [r0+12]\n"
      "iff (r10 >= r6) goto .Lgrain10_exit0%=\n"
      "r11 = r11 + r5 (f) #\n"
      "r4 = [r3+4]\n"
      "iff (r11 >= r2) goto .Lgrain10_o5%=\n"
      ".Lgrain10_b5%=:\n"
      "r14 = r8 * r4 (f) #\n"
      "r4 = [r0+0]\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r6 = [r0+8]\n"
      "r9_r8 <<= 9\n"
      "r13 = utof(r8) #\n"
      "r5 = [r0+-4]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+20]\n"
      "r12 = r12 + r6 (f) #\n"
      "r3 = [r3+0]\n"
      "iff (r12 >= r2) goto .Lgrain10_o6%=\n"
      ".Lgrain10_b6%=:\n"
      "r15 = r3 + r14 (f) #\n"
      "r3 = [r4+0]\n"
      "r8 = ftou(r12) (trunc) #\n"
      "r6 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r14 = utof(r8) #\n"
      "r2 = [r0+-20]\n"
      "r8 = r15 + r7 (f) #\n"
      "r7 = [r0+-4]\n"
      "r6 <= insert(r9, p:3, l:9) #\n"
      "r4 = [r4+4]\n"
      "iff (r12 < r5) goto .Lgrain10_o7%=\n"
      ".Lgrain10_b7%=:\n"
      "iff (r11 < r7) goto .Lgrain10_o8%=\n"
      ".Lgrain10_b8%=:\n"
      "r9 = r13 * r4 (f) #\n"
      "r4 = [r6+4]\n"
      "r9 = r3 + r9 (f) #\n"
      "r5 = [r6+0]\n"
      "r13 = r14 * r4 (f) #\n"
      "r3 = [r0+-8]\n"
      "r13 = r5 + r13 (f) #\n"
      "r6 = [r0+32]\n"
      "r4 = r8 * r9 (f) #\n"
      "r7 = [r0+4]\n"
      "r5 = r8 * r13 (f) #\n"
      "[r0+60] = r4\n"
      "r8 = r5 + r4 (f) #\n"
      "[r0+56] = r5\n"
      "r4 = r8 * r3 (f) #\n"
      "r5 = [r0+36]\n"
      "if (r1 != r2) goto .Lgrain10_loop%=\n"
      "goto .Lgrain10_exit0%=\n"
      ".Lgrain10_o1%=:\n"
      "r11 = r11 - r2 (f)\n"
      "goto .Lgrain10_b1%=\n"
      ".Lgrain10_o2%=:\n"
      "r12 = r12 - r2 (f)\n"
      "goto .Lgrain10_b2%=\n"
      ".Lgrain10_o3%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r12 * r14 (f)\n"
      "goto .Lgrain10_b3%=\n"
      ".Lgrain10_o4%=:\n"
      "r13 = 0x44000000\n"
      "r13 = r11 * r13 (f)\n"
      "goto .Lgrain10_b4%=\n"
      ".Lgrain10_o5%=:\n"
      "r11 = r11 - r2 (f)\n"
      "goto .Lgrain10_b5%=\n"
      ".Lgrain10_o6%=:\n"
      "r12 = r12 - r2 (f)\n"
      "goto .Lgrain10_b6%=\n"
      ".Lgrain10_o7%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r12 * r14 (f)\n"
      "goto .Lgrain10_b7%=\n"
      ".Lgrain10_o8%=:\n"
      "r13 = 0x44000000\n"
      "r13 = r11 * r13 (f)\n"
      "goto .Lgrain10_b8%=\n"
      ".Lgrain10_exit0%=:\n"
      ".Lgrain10_done%=:\n"
      : "+r"(r10), "+r"(r12), "+r"(r11), "+r"(r4), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r5", "r6", "r7", "r8", "r9", "r13", "r14", "r15", "cc", "memory");
  phase = r10;
  f = r12;
  o = r11;
  sum = r4;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_grain01(
    const void* constants,
    float& phase,
    float& f,
    float& o,
    float& sum,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r12 __asm__("r12") = phase;
  register float r11 __asm__("r11") = f;
  register float r10 __asm__("r10") = o;
  register float r3 __asm__("r3") = sum;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r6 = [r0+40]\n"
      "r5 = [r0+44]\n"
      "r7 = [r0+4]\n"
      ".Lgrain01_loop%=:\n"
      "r12 = r12 + r7 (f) #\n"
      "[r1++=4] = r3\n"
      "r8 = r12 * r6 (f) #\n"
      "r2 = [r0+0]\n"
      "r14 = r8 + r5 (f) #\n"
      "r4 = [r0+-16]\n"
      "r8 = ftoi(r14) (trunc) #\n"
      "r3 = [r0+16]\n"
      "r9_r8 <<= 13\n"
      "r13 = utof(r8) #\n"
      "r6 = [r0+-12]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+8]\n"
      "iff (r12 >= r6) goto .Lgrain01_exit0%=\n"
      "iff (r14 >= r4) goto .Lgrain01_exit0%=\n"
      "r11 = r11 + r5 (f) #\n"
      "r5 = [r2+4]\n"
      "iff (r11 >= r3) goto .Lgrain01_o1%=\n"
      ".Lgrain01_b1%=:\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r4 = [r0+0]\n"
      "r13 = r13 * r5 (f) #\n"
      "r5 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+12]\n"
      "r14 = utof(r8) #\n"
      "r6 = [r0+-4]\n"
      "r10 = r10 + r7 (f) #\n"
      "r7 = [r0+-4]\n"
      "iff (r10 >= r3) goto .Lgrain01_o2%=\n"
      ".Lgrain01_b2%=:\n"
      "r8 = ftou(r10) (trunc) #\n"
      "r3 = [r0+52]\n"
      "iff (r11 < r7) goto .Lgrain01_o3%=\n"
      ".Lgrain01_b3%=:\n"
      "r9_r8 <<= 9\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r2 = [r2+0]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r5+4]\n"
      "r8 = r2 + r13 (f) #\n"
      "r2 = [r5+0]\n"
      "r13 = r14 * r7 (f) #\n"
      "r5 = [r4+4]\n"
      "iff (r10 < r6) goto .Lgrain01_o4%=\n"
      ".Lgrain01_b4%=:\n"
      "r14 = r9 * r5 (f) #\n"
      "r5 = [r0+48]\n"
      "r9 = r2 + r13 (f) #\n"
      "r4 = [r4+0]\n"
      "r9 = r9 + r5 (f) #\n"
      "r2 = [r0+-20]\n"
      "r13 = r4 + r14 (f) #\n"
      "r4 = [r0+20]\n"
      "r13 = r13 + r5 (f) #\n"
      "r6 = [r0+40]\n"
      "r14 = r8 + r4 (f) #\n"
      "r7 = [r0+4]\n"
      "r8 = r14 * r9 (f) #\n"
      "r5 = [r0+44]\n"
      "r9 = r14 * r13 (f)\n"
      "r4 = r8 / r3 (f)\n"
      "r3 = r9 / r3 (f) #\n"
      "[r0+56] = r4\n"
      "r3 = r4 + r3 (f) #\n"
      "[r0+60] = r3\n"
      "if (r1 == r2) goto .Lgrain01_done%=\n"
      "r12 = r12 + r7 (f) #\n"
      "[r1++=4] = r3\n"
      "r8 = r12 * r6 (f) #\n"
      "r2 = [r0+0]\n"
      "r14 = r8 + r5 (f) #\n"
      "r4 = [r0+-16]\n"
      "r8 = ftoi(r14) (trunc) #\n"
      "r3 = [r0+16]\n"
      "r9_r8 <<= 13\n"
      "r13 = utof(r8) #\n"
      "r6 = [r0+-12]\n"
      "r2 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r0+8]\n"
      "iff (r12 >= r6) goto .Lgrain01_exit0%=\n"
      "iff (r14 >= r4) goto .Lgrain01_exit0%=\n"
      "r11 = r11 + r5 (f) #\n"
      "r5 = [r2+4]\n"
      "iff (r11 >= r3) goto .Lgrain01_o5%=\n"
      ".Lgrain01_b5%=:\n"
      "r8 = ftou(r11) (trunc) #\n"
      "r4 = [r0+0]\n"
      "r13 = r13 * r5 (f) #\n"
      "r5 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r5 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+12]\n"
      "r14 = utof(r8) #\n"
      "r6 = [r0+-4]\n"
      "r10 = r10 + r7 (f) #\n"
      "r7 = [r0+-4]\n"
      "iff (r10 >= r3) goto .Lgrain01_o6%=\n"
      ".Lgrain01_b6%=:\n"
      "r8 = ftou(r10) (trunc) #\n"
      "r3 = [r0+52]\n"
      "iff (r11 < r7) goto .Lgrain01_o7%=\n"
      ".Lgrain01_b7%=:\n"
      "r9_r8 <<= 9\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r2 = [r2+0]\n"
      "r9 = utof(r8) #\n"
      "r7 = [r5+4]\n"
      "r8 = r2 + r13 (f) #\n"
      "r2 = [r5+0]\n"
      "r13 = r14 * r7 (f) #\n"
      "r5 = [r4+4]\n"
      "iff (r10 < r6) goto .Lgrain01_o8%=\n"
      ".Lgrain01_b8%=:\n"
      "r14 = r9 * r5 (f) #\n"
      "r5 = [r0+48]\n"
      "r9 = r2 + r13 (f) #\n"
      "r4 = [r4+0]\n"
      "r9 = r9 + r5 (f) #\n"
      "r2 = [r0+-20]\n"
      "r13 = r4 + r14 (f) #\n"
      "r4 = [r0+20]\n"
      "r13 = r13 + r5 (f) #\n"
      "r6 = [r0+40]\n"
      "r14 = r8 + r4 (f) #\n"
      "r7 = [r0+4]\n"
      "r8 = r14 * r9 (f) #\n"
      "r5 = [r0+44]\n"
      "r9 = r14 * r13 (f)\n"
      "r4 = r8 / r3 (f)\n"
      "r3 = r9 / r3 (f) #\n"
      "[r0+56] = r4\n"
      "r3 = r4 + r3 (f) #\n"
      "[r0+60] = r3\n"
      "if (r1 != r2) goto .Lgrain01_loop%=\n"
      "goto .Lgrain01_exit0%=\n"
      ".Lgrain01_o1%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lgrain01_b1%=\n"
      ".Lgrain01_o2%=:\n"
      "r10 = r10 - r3 (f)\n"
      "goto .Lgrain01_b2%=\n"
      ".Lgrain01_o3%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r11 * r14 (f)\n"
      "goto .Lgrain01_b3%=\n"
      ".Lgrain01_o4%=:\n"
      "r9 = 0x44000000\n"
      "r9 = r10 * r9 (f)\n"
      "goto .Lgrain01_b4%=\n"
      ".Lgrain01_o5%=:\n"
      "r11 = r11 - r3 (f)\n"
      "goto .Lgrain01_b5%=\n"
      ".Lgrain01_o6%=:\n"
      "r10 = r10 - r3 (f)\n"
      "goto .Lgrain01_b6%=\n"
      ".Lgrain01_o7%=:\n"
      "r14 = 0x44000000\n"
      "r14 = r11 * r14 (f)\n"
      "goto .Lgrain01_b7%=\n"
      ".Lgrain01_o8%=:\n"
      "r9 = 0x44000000\n"
      "r9 = r10 * r9 (f)\n"
      "goto .Lgrain01_b8%=\n"
      ".Lgrain01_exit0%=:\n"
      ".Lgrain01_done%=:\n"
      : "+r"(r12), "+r"(r11), "+r"(r10), "+r"(r3), "+r"(r1)
      : "r"(r0)
      : "r2", "r4", "r5", "r6", "r7", "r8", "r9", "r13", "r14", "r15", "cc", "memory");
  phase = r12;
  f = r11;
  o = r10;
  sum = r3;
  out = r1;
}

static __attribute__((always_inline)) inline void R3_grain00(
    const void* constants,
    float& phase,
    float& f,
    float& o,
    float& sum,
    float*& out) {
  register const void* r0 __asm__("r0") = constants;
  register float r14 __asm__("r14") = phase;
  register float r13 __asm__("r13") = f;
  register float r12 __asm__("r12") = o;
  register float r4 __asm__("r4") = sum;
  register float* r1 __asm__("r1") = out;
  __asm__ volatile(
      "r6 = [r0+40]\n"
      "r5 = [r0+44]\n"
      "r7 = [r0+4]\n"
      ".Lgrain00_loop%=:\n"
      "r14 = r14 + r7 (f) #\n"
      "[r1++=4] = r4\n"
      "r8 = r14 * r6 (f) #\n"
      "r3 = [r0+0]\n"
      "r10 = r8 + r5 (f) #\n"
      "r2 = [r0+-12]\n"
      "r8 = ftoi(r10) (trunc) #\n"
      "r6 = [r0+-16]\n"
      "r9_r8 <<= 13\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+8]\n"
      "r9 = utof(r8) #\n"
      "r5 = [r0+16]\n"
      "iff (r10 >= r6) goto .Lgrain00_exit0%=\n"
      "iff (r14 >= r2) goto .Lgrain00_exit0%=\n"
      "r13 = r13 + r7 (f) #\n"
      "r4 = [r0+12]\n"
      "iff (r13 >= r5) goto .Lgrain00_o1%=\n"
      ".Lgrain00_b1%=:\n"
      "r8 = ftou(r13) (trunc) #\n"
      "r2 = [r0+-20]\n"
      "r12 = r12 + r4 (f) #\n"
      "r4 = [r3+4]\n"
      "iff (r12 >= r5) goto .Lgrain00_o2%=\n"
      ".Lgrain00_b2%=:\n"
      "r9 = r9 * r4 (f) #\n"
      "r4 = [r3+0]\n"
      "r10 = ftou(r12) (trunc) #\n"
      "r3 = [r0+-4]\n"
      "r15 = r4 + r9 (f) #\n"
      "r5 = [r0+0]\n"
      "r11_r10 <<= 9\n"
      "r5 <= insert(r11, p:3, l:9) #\n"
      "r6 = [r0+-4]\n"
      "r10 = utof(r10) #\n"
      "r4 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r8 = utof(r8) #\n"
      "r7 = [r5+0]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r5+4]\n"
      "iff (r13 < r6) goto .Lgrain00_o3%=\n"
      ".Lgrain00_b3%=:\n"
      "iff (r12 < r3) goto .Lgrain00_o4%=\n"
      ".Lgrain00_b4%=:\n"
      "r9 = r10 * r5 (f) #\n"
      "r3 = [r4+4]\n"
      "r9 = r7 + r9 (f) #\n"
      "r5 = [r4+0]\n"
      "r8 = r8 * r3 (f) #\n"
      "r4 = [r0+20]\n"
      "r8 = r5 + r8 (f) #\n"
      "r3 = [r0+-8]\n"
      "r10 = r15 + r4 (f) #\n"
      "r6 = [r0+40]\n"
      "r4 = r10 * r8 (f) #\n"
      "r7 = [r0+4]\n"
      "r5 = r10 * r9 (f) #\n"
      "[r0+56] = r4\n"
      "r8 = r4 + r5 (f) #\n"
      "[r0+60] = r5\n"
      "r4 = r8 * r3 (f) #\n"
      "r5 = [r0+44]\n"
      "if (r1 == r2) goto .Lgrain00_done%=\n"
      "r14 = r14 + r7 (f) #\n"
      "[r1++=4] = r4\n"
      "r8 = r14 * r6 (f) #\n"
      "r3 = [r0+0]\n"
      "r10 = r8 + r5 (f) #\n"
      "r2 = [r0+-12]\n"
      "r8 = ftoi(r10) (trunc) #\n"
      "r6 = [r0+-16]\n"
      "r9_r8 <<= 13\n"
      "r3 <= insert(r9, p:3, l:9) #\n"
      "r7 = [r0+8]\n"
      "r9 = utof(r8) #\n"
      "r5 = [r0+16]\n"
      "iff (r10 >= r6) goto .Lgrain00_exit0%=\n"
      "iff (r14 >= r2) goto .Lgrain00_exit0%=\n"
      "r13 = r13 + r7 (f) #\n"
      "r4 = [r0+12]\n"
      "iff (r13 >= r5) goto .Lgrain00_o5%=\n"
      ".Lgrain00_b5%=:\n"
      "r8 = ftou(r13) (trunc) #\n"
      "r2 = [r0+-20]\n"
      "r12 = r12 + r4 (f) #\n"
      "r4 = [r3+4]\n"
      "iff (r12 >= r5) goto .Lgrain00_o6%=\n"
      ".Lgrain00_b6%=:\n"
      "r9 = r9 * r4 (f) #\n"
      "r4 = [r3+0]\n"
      "r10 = ftou(r12) (trunc) #\n"
      "r3 = [r0+-4]\n"
      "r15 = r4 + r9 (f) #\n"
      "r5 = [r0+0]\n"
      "r11_r10 <<= 9\n"
      "r5 <= insert(r11, p:3, l:9) #\n"
      "r6 = [r0+-4]\n"
      "r10 = utof(r10) #\n"
      "r4 = [r0+0]\n"
      "r9_r8 <<= 9\n"
      "r8 = utof(r8) #\n"
      "r7 = [r5+0]\n"
      "r4 <= insert(r9, p:3, l:9) #\n"
      "r5 = [r5+4]\n"
      "iff (r13 < r6) goto .Lgrain00_o7%=\n"
      ".Lgrain00_b7%=:\n"
      "iff (r12 < r3) goto .Lgrain00_o8%=\n"
      ".Lgrain00_b8%=:\n"
      "r9 = r10 * r5 (f) #\n"
      "r3 = [r4+4]\n"
      "r9 = r7 + r9 (f) #\n"
      "r5 = [r4+0]\n"
      "r8 = r8 * r3 (f) #\n"
      "r4 = [r0+20]\n"
      "r8 = r5 + r8 (f) #\n"
      "r3 = [r0+-8]\n"
      "r10 = r15 + r4 (f) #\n"
      "r6 = [r0+40]\n"
      "r4 = r10 * r8 (f) #\n"
      "r7 = [r0+4]\n"
      "r5 = r10 * r9 (f) #\n"
      "[r0+56] = r4\n"
      "r8 = r4 + r5 (f) #\n"
      "[r0+60] = r5\n"
      "r4 = r8 * r3 (f) #\n"
      "r5 = [r0+44]\n"
      "if (r1 != r2) goto .Lgrain00_loop%=\n"
      "goto .Lgrain00_exit0%=\n"
      ".Lgrain00_o1%=:\n"
      "r13 = r13 - r5 (f)\n"
      "goto .Lgrain00_b1%=\n"
      ".Lgrain00_o2%=:\n"
      "r12 = r12 - r5 (f)\n"
      "goto .Lgrain00_b2%=\n"
      ".Lgrain00_o3%=:\n"
      "r8 = 0x44000000\n"
      "r8 = r13 * r8 (f)\n"
      "goto .Lgrain00_b3%=\n"
      ".Lgrain00_o4%=:\n"
      "r10 = 0x44000000\n"
      "r10 = r12 * r10 (f)\n"
      "goto .Lgrain00_b4%=\n"
      ".Lgrain00_o5%=:\n"
      "r13 = r13 - r5 (f)\n"
      "goto .Lgrain00_b5%=\n"
      ".Lgrain00_o6%=:\n"
      "r12 = r12 - r5 (f)\n"
      "goto .Lgrain00_b6%=\n"
      ".Lgrain00_o7%=:\n"
      "r8 = 0x44000000\n"
      "r8 = r13 * r8 (f)\n"
      "goto .Lgrain00_b7%=\n"
      ".Lgrain00_o8%=:\n"
      "r10 = 0x44000000\n"
      "r10 = r12 * r10 (f)\n"
      "goto .Lgrain00_b8%=\n"
      ".Lgrain00_exit0%=:\n"
      ".Lgrain00_done%=:\n"
      : "+r"(r14), "+r"(r13), "+r"(r12), "+r"(r4), "+r"(r1)
      : "r"(r0)
      : "r2", "r3", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r15", "cc", "memory");
  phase = r14;
  f = r13;
  o = r12;
  sum = r4;
  out = r1;
}
#endif

class GrainletOscillator {
 public:
  GrainletOscillator() { }
  ~GrainletOscillator() { }

  void Init() {
    carrier_phase_ = 0.0f;
    formant_phase_ = 0.0f;
    next_sample_ = 0.0f;
  
    carrier_frequency_ = 0.0f;
    formant_frequency_ = 0.0f;
    carrier_shape_ = 0.0f;
    carrier_bleed_ = 0.0f;
  }
  
  // Both synchronized formants use the same carrier and modulation ramps.
  // The engine consumes the sum. Other callers may still request
  // separate formants in the two output buffers.
  template<bool sum = false>
  void RenderPair(
      GrainletOscillator& other,
      float carrier_frequency,
      float formant_frequency,
      float other_formant_frequency,
      float carrier_shape,
      float carrier_bleed,
      float* out,
      float* aux,
      size_t size) {
    {
      const float max_carrier_frequency = kMaxFrequency * 0.5f;
      const float carrier_target =
          FiniteMin(carrier_frequency, max_carrier_frequency);
      const float formant_target = FiniteMin(formant_frequency, kMaxFrequency);
      const float other_target =
          FiniteMin(other_formant_frequency, kMaxFrequency);
      if (RampHolds(carrier_frequency_, carrier_target, size) &&
          RampHolds(formant_frequency_, formant_target, size) &&
          RampHolds(other.formant_frequency_, other_target, size) &&
          RampHolds(carrier_shape_, carrier_shape, size) &&
          RampHolds(carrier_bleed_, carrier_bleed, size)) {
        RenderPairSteady<sum>(other, out, aux, size);
        other.carrier_phase_ = carrier_phase_;
        other.carrier_frequency_ = carrier_frequency_;
        other.carrier_shape_ = carrier_shape_;
        other.carrier_bleed_ = carrier_bleed_;
        return;
      }
      stmlib::ParameterInterpolator carrier_frequency_modulation(
          &carrier_frequency_, carrier_target, size);
      stmlib::ParameterInterpolator formant_frequency_modulation(
          &formant_frequency_, formant_target, size);
      stmlib::ParameterInterpolator other_frequency_modulation(
          &other.formant_frequency_, other_target, size);
      stmlib::ParameterInterpolator shape_modulation(&carrier_shape_, carrier_shape, size);
      stmlib::ParameterInterpolator bleed_modulation(&carrier_bleed_, carrier_bleed, size);

      float phase = carrier_phase_;
      float formant = formant_phase_;
      float other_formant = other.formant_phase_;
      float next = next_sample_;
      float other_next = other.next_sample_;
      while (size--) {
        float sample = next;
        float other_sample = other_next;
        next = 0.0f;
        other_next = 0.0f;
        const float f0 = carrier_frequency_modulation.Next();
        const float f1 = formant_frequency_modulation.Next();
        const float f2 = other_frequency_modulation.Next();
        const float shape = shape_modulation.Next();
        phase += f0;
        if (__builtin_expect(phase >= 1.0f, 0)) {
          phase -= 1.0f;
          const float t = phase / f0;
          // Sample before advancing the bleed ramp. The target rounds
          // the reset denominator separately from the next grainlet.
          const float bleed = bleed_modulation.subsample(1.0f);
          const float step = ResetStep(shape, bleed);
          const float front = step * stmlib::ThisBlepSample(t);
          const float tail = step * stmlib::NextBlepSample(t);
          sample += front;
          other_sample += front;
          next += tail;
          other_next += tail;
          formant = t * f1;
          other_formant = t * f2;
        } else {
          formant += f1;
          if (__builtin_expect(formant >= 1.0f, 0)) formant -= 1.0f;
          other_formant += f2;
          if (__builtin_expect(other_formant >= 1.0f, 0)) other_formant -= 1.0f;
        }
        if (sum) {
          *out++ = sample + other_sample;
        } else {
          *out++ = sample;
          *aux++ = other_sample;
        }
        const float carrier = Carrier(phase, shape);
        const float bleed = bleed_modulation.Next();
        // Both formants are back in [0, 1). Keep the BLEP tails and
        // advance every ramp even when the carrier is silent.
        // With zero bleed, the denominator is exactly one.
        if (__builtin_expect(carrier != 0.0f, 1)) {
          next += carrier * (ReadFormant(formant) + bleed) / (1.0f + bleed);
          other_next += carrier * (ReadFormant(other_formant) + bleed) / (1.0f + bleed);
        }
      }
      carrier_phase_ = phase;
      formant_phase_ = formant;
      other.formant_phase_ = other_formant;
      next_sample_ = next;
      other.next_sample_ = other_next;
    }
    // Keep both oscillators' state consistent through block boundaries.
    other.carrier_phase_ = carrier_phase_;
    other.carrier_frequency_ = carrier_frequency_;
    other.carrier_shape_ = carrier_shape_;
    other.carrier_bleed_ = carrier_bleed_;
  }

 private:
  static inline float ReadFormant(float phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep two table bases for R3 scaled-index loads. Both formants
    // already wrap their phases before entering this interpolation.
    const float cell = phase * kSineLUTSize;
    MAKE_INTEGRAL_FRACTIONAL(cell);
    const float a = lut_sine[cell_integral];
    const float* second = lut_sine + 1;
    __asm__("" : "+r"(second));
    return a + (second[cell_integral] - a) * cell_fractional;
#else
    return SineNoWrap(phase);
#endif
  }

  // The sine at a position already scaled to table cells.
  static inline __attribute__((always_inline)) float ReadCell(
      float cell, int mask) {
    MAKE_INTEGRAL_FRACTIONAL(cell);
    const int index = cell_integral & mask;
    const float a = lut_sine[index];
    const float b = SineNextTap(index);
    return a + (b - a) * cell_fractional;
  }

  // The carrier starts a quarter cycle in, or later. Its position then has
  // at most 28 fractional bits (see ReadOffsetSine).
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
  static constexpr float kCarrierCycle = 268435456.0f;
  static inline __attribute__((always_inline)) float ReadCarrier(float x) {
    return SinePhaseWord(static_cast<uint32_t>(static_cast<int32_t>(x)) << 4);
  }
#else
  static constexpr float kCarrierCycle = 512.0f;
  static inline __attribute__((always_inline)) float ReadCarrier(float x) {
    return ReadCell(x, (1 << kSineLUTBits) - 1);
  }
#endif

  struct SteadyShape {
    float gain;   // Slope of the only or of the first segment.
    float base;   // One segment: where it starts and ends.
    float limit;
    float breakpoint;
    float second_width;
  };

  // Block with steady controls: no ramps; the carrier shape curve and the
  // grainlet normalisation are set up once per block from the current state.
  template<bool sum>
  void RenderPairSteady(
      GrainletOscillator& other, float* out, float* aux, size_t size) {
    const float shape = carrier_shape_;
    float shape_scaled = shape * 3.0f;
    MAKE_INTEGRAL_FRACTIONAL(shape_scaled);
    const float t = 1.0f - shape_scaled_fractional;
    SteadyShape curve = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    // Scaling by the power of two carrier cycle here does not change rounding.
    if (shape_scaled_integral == 0) {
      const float k0 = 1.0f + t * t * t * 15.0f;
      curve.gain = k0 * kCarrierCycle;
      curve.base = 0.75f * kCarrierCycle;
      curve.limit = 1.75f * kCarrierCycle;
    } else if (shape_scaled_integral == 1) {
      const float bp = 0.001f + 0.499f * t * t * t;
      const float k1a = 0.5f / bp;
      curve.gain = k1a * kCarrierCycle;
      curve.breakpoint = bp;
      curve.second_width = 1.0f - bp;
    } else {
      const float t2 = 1.0f - t;
      const float k2 = 0.5f + t2 * t2 * t2 * 14.5f;
      curve.gain = k2 * kCarrierCycle;
      curve.base = 0.25f * kCarrierCycle;
      curve.limit = 0.75f * kCarrierCycle;
    }
    const bool bled = carrier_bleed_ != 0.0f;
#if PLAITS_GRAINLET_KERNELS
    if (sum) {
      RenderSum(other, curve, shape_scaled_integral == 1, bled, out, size);
      return;
    }
#endif
    if (shape_scaled_integral != 1) {
      if (bled) {
        RenderPairLoop<sum, false, true, false>(other, curve, out, aux, size);
      } else {
        RenderPairLoop<sum, false, false, false>(other, curve, out, aux, size);
      }
    } else if (bled) {
      RenderPairLoop<sum, true, true, false>(other, curve, out, aux, size);
    } else if (formant_phase_ == other.formant_phase_ &&
               formant_frequency_ == other.formant_frequency_) {
      // Equal phases and frequencies stay equal, through resets too.
      RenderPairLoop<sum, true, false, true>(other, curve, out, aux, size);
    } else {
      RenderPairLoop<sum, true, false, false>(other, curve, out, aux, size);
    }
  }

#if PLAITS_GRAINLET_KERNELS
  __attribute__((noinline)) void RenderSum(
      GrainletOscillator& other, const SteadyShape& curve,
      bool two_segments, bool bled, float* out, size_t size) {
#pragma clang fp reassociate(off)
    const float cycle = 4294967296.0f;
    const float bleed = carrier_bleed_;
    // Without a bleed the factor of 1/4 of the carrier applies to the sum.
    const float unit = bled ? 1.0f : 0.25f;
    const float f0 = carrier_frequency_;
    GrainletConstants k;
    k.end = out + size;
    // The first segment of two ends at the breakpoint, not at a position.
    k.limit = two_segments ? 1e30f : curve.limit;
    k.plim = two_segments ? curve.breakpoint : 1.0f;
    k.quarter = 0.25f;
    k.cell = 8388608.0f;
    k.sine = fm1_sine_pairs;
    k.f0 = f0;
    k.f1 = formant_frequency_ * cycle;
    k.f2 = other.formant_frequency_ * cycle;
    k.one32 = cycle;
    k.one = 1.0f;
    k.half = 0.5f;
    k.q75 = 0.75f;
    k.bp = curve.breakpoint;
    k.width = curve.second_width * 2.0f;
    k.gain = curve.gain;
    k.base = two_segments ? 0.75f * kCarrierCycle : curve.base;
    k.bleed = bleed;
    k.norm = (1.0f + bleed) * 4.0f;
    k.next = next_sample_ * (bled ? 1.0f : 4.0f);
    k.other = other.next_sample_ * (bled ? 1.0f : 4.0f);
    float phase = carrier_phase_;
    float formant = formant_phase_ * cycle;
    float other_formant = other.formant_phase_ * cycle;
    float* const end = out + size;
    do {
      float sum = (k.next + k.other) * unit;
      if (two_segments && phase >= k.bp) {
        if (bled) {
          R3_grain11(k.origin(), phase, formant, other_formant, sum, out);
        } else {
          R3_grain10(k.origin(), phase, formant, other_formant, sum, out);
        }
        if (phase < 1.0f) break;
      } else {
        if (bled) {
          R3_grain01(k.origin(), phase, formant, other_formant, sum, out);
        } else {
          R3_grain00(k.origin(), phase, formant, other_formant, sum, out);
        }
        if (phase < k.plim && phase * k.gain + k.base < k.limit) break;
      }
      // One sample across the event, from its advanced carrier phase.
     event:
      float tail = 0.0f;
      if (phase >= 1.0f) {
        phase -= 1.0f;
        const float t = phase / f0;
        if (!two_segments && bled) {
          const float step = ResetStep(carrier_shape_, bleed);
          const float front = step * stmlib::ThisBlepSample(t);
          tail = step * stmlib::NextBlepSample(t);
          out[-1] = (k.next + front) + (k.other + front);
        }
        formant = t * k.f1;
        other_formant = t * k.f2;
      } else {
        formant += k.f1;
        if (formant >= cycle) formant -= cycle;
        other_formant += k.f2;
        if (other_formant >= cycle) other_formant -= cycle;
      }
      float position;
      if (two_segments && phase >= k.bp) {
        position = 0.5f * kCarrierCycle +
            (phase - k.bp) * (0.5f * kCarrierCycle) / curve.second_width;
        position += 0.75f * kCarrierCycle;
      } else {
        position = phase * k.gain + k.base;
        if (position >= k.limit) {
          // Silent until the next reset.
          k.next = k.other = tail;
          while (out != end) {
            *out++ = k.next + k.other;
            phase += f0;
            if (phase >= 1.0f) goto event;
            k.next = k.other = 0.0f;
            formant += k.f1;
            if (formant >= cycle) formant -= cycle;
            other_formant += k.f2;
            if (other_formant >= cycle) other_formant -= cycle;
          }
          break;
        }
      }
      const float carrier = ReadCarrier(position) + 1.0f;
      const float per_cell = 1.0f / k.cell;
      float a = ReadCell(formant * per_cell, -1);
      float b = ReadCell(other_formant * per_cell, -1);
      if (bled) {
        a = carrier * (a + bleed) / k.norm;
        b = carrier * (b + bleed) / k.norm;
      } else {
        a *= carrier;
        b *= carrier;
      }
      k.next = tail + a;
      k.other = tail + b;
    } while (out != end);
    carrier_phase_ = phase;
    formant_phase_ = formant * (1.0f / cycle);
    other.formant_phase_ = other_formant * (1.0f / cycle);
    next_sample_ = k.next * unit;
    other.next_sample_ = k.other * unit;
  }
#endif

  template<bool sum, bool two_segments, bool bled, bool unison>
  __attribute__((noinline)) void RenderPairLoop(
      GrainletOscillator& other, const SteadyShape& curve,
      float* out, float* aux, size_t size) {
    // Only the third shape with some bleed jumps at a reset (see ResetStep).
    // The step of the first is zero.
    const bool jumps = !two_segments && bled;
    const float f0 = carrier_frequency_;
    // The formant phases run in table cells. Scaling a phase and its
    // increment by the same power of two leaves every rounding unchanged.
    const float cells = kSineLUTSize;
    const float f1 = formant_frequency_ * cells;
    const float f2 = other.formant_frequency_ * cells;
    const float bleed = carrier_bleed_;
    const float cycle = kCarrierCycle;
    const float gain = curve.gain;
    const float bp = curve.breakpoint;
    const float second_width = curve.second_width;
    const float norm = 1.0f + bleed;

    float phase = carrier_phase_;
    float formant = formant_phase_ * cells;
    float other_formant = other.formant_phase_ * cells;
    float next = next_sample_;
    float other_next = other.next_sample_;
    while (size--) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
      float sample = next;
      float other_sample = other_next;
      float tail = 0.0f;
      phase += f0;
      if (__builtin_expect(phase >= 1.0f, 0)) {
        phase -= 1.0f;
        const float tt = phase / f0;
        if (jumps) {
          const float step = ResetStep(carrier_shape_, bleed);
          const float front = step * stmlib::ThisBlepSample(tt);
          tail = step * stmlib::NextBlepSample(tt);
          sample += front;
          other_sample += front;
        }
        formant = tt * f1;
        if (!unison) other_formant = tt * f2;
      } else {
        formant += f1;
        if (__builtin_expect(formant >= cells, 0)) formant -= cells;
        if (!unison) {
          other_formant += f2;
          if (__builtin_expect(other_formant >= cells, 0)) {
            other_formant -= cells;
          }
        }
      }
      if (sum) {
        *out++ = sample + other_sample;
      } else {
        *out++ = sample;
        *aux++ = other_sample;
      }

      float position;
      if (two_segments) {
        if (__builtin_expect(phase < bp, 0)) {
          position = phase * gain;
        } else {
          // Divide the phase difference directly. A rounded reciprocal
          // moves the waveform on the other side of the breakpoint.
          position = 0.5f * cycle + (phase - bp) * (0.5f * cycle) / second_width;
        }
        position += 0.75f * cycle;
      } else {
        position = phase * gain + curve.base;
        // At the end of the grainlet the sine is exactly -1, and the
        // carrier exactly zero.
        if (position >= curve.limit) {
          next = other_next = tail;
          continue;
        }
      }
      const float carrier = ReadCarrier(position) + 1.0f;
      float value = ReadCell(formant, -1);
      float other_value = unison ? 0.0f : ReadCell(other_formant, -1);
      const float level = carrier * 0.25f;
      if (bled) {
        value = level * (value + bleed) / norm;
        other_value = level * (other_value + bleed) / norm;
      } else {
        value *= level;
        other_value *= level;
      }
      if (unison) other_value = value;
      // Without a jump there is no tail to add to.
      next = jumps ? tail + value : value;
      other_next = jumps ? tail + other_value : other_value;
    }
    carrier_phase_ = phase;
    const float per_cell = 1.0f / kSineLUTSize;
    formant_phase_ = formant * per_cell;
    other.formant_phase_ = (unison ? formant : other_formant) * per_cell;
    next_sample_ = next;
    other.next_sample_ = other_next;
  }

  // The two clipped phases, 1.75 and 0.75, both land exactly on
  // lut_sine[384] = -1. Their shifted and scaled carrier is zero.
  inline float Carrier(float phase, float shape) {
    shape *= 3.0f;
    // The first two shape ranges use 1 minus the fractional part.
    // Only the third needs the integer part, including the 3.0 endpoint.
    if (__builtin_expect(shape < 1.0f, 1)) {
      const float t = 1.0f - shape;
      phase = phase * (1.0f + t * t * t * 15.0f);
      if (__builtin_expect(phase >= 1.0f, 0)) {
        return 0.0f;
      }
      phase += 0.75f;
    } else if (shape < 2.0f) {
      const float t = 2.0f - shape;
      float breakpoint = 0.001f + 0.499f * t * t * t;
      if (phase < breakpoint) {
        phase *= (0.5f / breakpoint);
      } else {
        phase = 0.5f + (phase - breakpoint) * 0.5f / (1.0f - breakpoint);
      }
      phase += 0.75f;
    } else {
      const float t = shape - static_cast<int32_t>(shape);
      phase = 0.25f + phase * (0.5f + t * t * t * 14.5f);
      if (phase >= 0.75f) return 0.0f;
    }
    return (ReadOffsetSine<false>(phase) + 1.0f) * 0.25f;
  }

  // At the carrier wrap the grainlet ends at zero in all three modes.
  // The first two also restart at zero. The third starts at the positive
  // sine peak, while both formants restart at sin(0).
  static inline float ResetStep(float shape, float bleed) {
    return shape * 3.0f >= 2.0f ? 0.5f * bleed / (1.0f + bleed) : 0.0f;
  }

  // Oscillator state.
  float carrier_phase_;
  float formant_phase_;
  float next_sample_;

  // For interpolation of parameters.
  float carrier_frequency_;
  float formant_frequency_;
  float carrier_shape_;
  float carrier_bleed_;
  
  DISALLOW_COPY_AND_ASSIGN(GrainletOscillator);
};
  
}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_GRAINLET_OSCILLATOR_H_
