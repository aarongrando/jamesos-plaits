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
// FM Operator.

#ifndef PLAITS_DSP_FM_OPERATOR_H_
#define PLAITS_DSP_FM_OPERATOR_H_

#include <algorithm>

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#include "stmlib/dsp/dsp.h"

namespace plaits {

namespace fm {

#if FM1_PLAITS_SINE_PAIRS
#define FM1_FM_R3_KERNELS 1
#else
#define FM1_FM_R3_KERNELS 0
#endif

// In the R3 six-op engine the bus, accumulator and feedback samples carry
// a power of two, exact in the block-rate amplitude ramp. This removes a
// multiply from every external modulation input. SixOpEngine removes the
// scale at the final clipper.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Renderer frequency inputs are already in phase words per sample on R3.
constexpr float kFrequencyScale = 4294967296.0f;
// With this scale, a sample offset by 32 cycles converts to an integer with
// 26 bits below a cycle. See FM1_R3_MODULATE.
constexpr float kOperatorScale = 67108864.0f;  // 2^32 / 64
constexpr uint32_t kOperatorLimitBits = 0x4d800000u;  // 4 * 2^26
#else
constexpr float kFrequencyScale = 1.0f;
constexpr float kOperatorScale = 1.0f;
constexpr uint32_t kOperatorLimitBits = 0x40800000u;  // 4
#endif

struct Operator {
  enum ModulationSource {
    MODULATION_SOURCE_EXTERNAL = -2,
    MODULATION_SOURCE_NONE = -1,
    MODULATION_SOURCE_FEEDBACK = 0
  };

  inline void Reset() {
    phase = 0;
    amplitude = 0.0f;
  }
  
  uint32_t phase;
  float amplitude;
};

#if FM1_FM_R3_KERNELS

// Each sine sample beside the slope to the next one, scaled for a phase
// fraction of 32 bits. The table is aligned to its size: inserting the index
// into any pointer to the table makes the address of an entry.


struct RenderCall;

// All that the renderers of a voice share, within reach of short loads.
// Sharing the reciprocal avoids a division in each of them. All operators
// must use the same reciprocal. Dividing each ramp separately can change the
// phase word selected by the next operator in a cascade.
struct RenderContext {
  float* bus[3];
  const RenderCall* call;  // The current one.
  const RenderCall* end;
  const float* target;
  float scale;  // 1 / size
  int32_t last_group;  // From the start of a bus to its last whole group.
  const float* pairs;
  // 2^(depth - 9), or a zero for a depth of 0. A negative zero marks a block
  // that can take the shortcut without feedback.
  float feedback_scale;
  float* feedback;  // Newer, older.
  const RenderCall* resume;
  size_t size;  // Never 0.
};

// The targets of an operator are its phase increment, as an integer, and at
// this distance from it, its amplitude multiplied by kOperatorScale. Voice
// limits both.
constexpr int kAmplitudeTarget = 6;

// Renderers follow the calls of an algorithm by themselves: each jumps to the
// next one, and the last one returns. They change all registers, and have no
// arguments that C++ could pass. See RenderCalls().
typedef void (*RenderFn)();

struct RenderCall {
  RenderFn render_fn;
  // Each call covers at most six operators and indexes three buses.
  uint8_t n;
  uint8_t input_index;
  uint8_t output_index;
  uint8_t reserved;
};

// R3 can issue a short load or store beside an arithmetic instruction. An
// address or a loaded word is never used by the next instruction. The
// compiler and the build's scheduler do not find this order by themselves.
//
// Registers of the renderers:
//   r0  operator        r8   phase of the next sample
//   r1  target          r12  phase increment
//   r2  output          r10  amplitude
//   r5  context         r11  amplitude increment
//   r7  call
// These are ready when a renderer starts, and r6 holds last_group. While
// rendering, r6 and r7 hold the phase word and the sample. r3 is scratch and
// r4 points into the table. The rest depends on the renderer.
//
// This is the same arithmetic as SinePhaseWord(x) * amplitude, followed
// by both ramps. Shifting r7 and r6 together leaves the index above the
// fraction. Bits left in r7 are above those that insert() takes.
#define FM1_R3_LOOKUP(phase, step, filler) \
    "r7_r6 <<= 9\n\t" \
    "r4 <= insert(r7, p:3, l:9)\n\t" \
    filler "\n\t" \
    "r6 = utof(r6)  #\n\t" \
    "r3 = [r4+4]\n\t" \
    phase " = " step " + " phase "  #\n\t" \
    "r7 = [r4+0]\n\t" \
    "r3 = r3 * r6 (f)\n\t"
#define FM1_R3_ADVANCE(a, d) a " = " a " + " d " (f)"
#define FM1_R3_ADVANCE0 FM1_R3_ADVANCE("r10", "r11")
#define FM1_R3_IDLE "r6 = r6"
// The phase of an operator without modulation is a pair of registers, the
// index above the fraction.
#define FM1_R3_FREE_NEXT "r4 <= insert(r9, p:3, l:9)\n\t"
// Convert a sample to a phase word, relative to the phase of an operator.
// The offset makes it positive and sets its rounding. Whole cycles drop out.
// A cycle spans 2^26 integer units. Shift by six for a full phase word.
// Pair the previous store with the conversion so its product is ready.
#define FM1_R3_MODULATE(x, offset, phase, pair) \
    "r6 = " x " + " offset " (f)\n\t" \
    "r6 = ftou(r6) (trunc)" pair "\n\t" \
    "r6 <<= 6\n\t" \
    "r6 = r6 + " phase "\n\t"
#define FM1_R3_OFFSET "0x4F000000"  // 32 * kOperatorScale
#define FM1_R3_STORE(x) "  #\n\t[r2++=4] = " x
#define FM1_R3_LOAD_BUS "  #\n\tr3 = [r2+0]"
#define FM1_R3_2(x) x x
#define FM1_R3_5(x) x x x x x
#define FM1_R3_11(x) FM1_R3_5(x) FM1_R3_5(x) x

// Load an operator from r0 and its targets from r1 and start its renderer,
// with the last instruction. r7 is the call.
#define FM1_R3_START(go) \
    "r4 = r4  #\n\t" \
    "r2 = b[r7+%[bus]] (u)\n\t" \
    "r3 = r3  #\n\t" \
    "r6 = [r1+0]\n\t" \
    "r4 = r4  #\n\t" \
    "r3 = [r0+0]\n\t" \
    "r12 = r6  #\n\t" \
    "r4 = [r0+4]\n\t" \
    "r8 = r3 + r6  #\n\t" \
    "r6 = [r1+24]\n\t" \
    "r10 = r4  #\n\t" \
    "[r5+%[call]] = r7\n\t" \
    "r11 = r6 - r4 (f)  #\n\t" \
    "r3 = [r5+%[scale]]\n\t" \
    "r2 = [r5+r2<<2]\n\t" \
    "r11 = r11 * r3 (f)  #\n\t" \
    "r3 = [r7+0]\n\t" \
    "r4 = r4  #\n\t" \
    "[r5+%[target]] = r1\n\t" \
    "r4 = r4  #\n\t" \
    "r6 = [r5+%[last]]\n\t" \
    go " r3\n\t"
#define FM1_R3_LAYOUT \
    [bus] "i"(__builtin_offsetof(RenderCall, output_index)), \
    [input] "i"(__builtin_offsetof(RenderCall, input_index)), \
    [call] "i"(__builtin_offsetof(RenderContext, call)), \
    [end] "i"(__builtin_offsetof(RenderContext, end)), \
    [target] "i"(__builtin_offsetof(RenderContext, target)), \
    [scale] "i"(__builtin_offsetof(RenderContext, scale)), \
    [last] "i"(__builtin_offsetof(RenderContext, last_group)), \
    [pairs] "i"(__builtin_offsetof(RenderContext, pairs)), \
    [feedback_scale] "i"(__builtin_offsetof(RenderContext, feedback_scale)), \
    [feedback] "i"(__builtin_offsetof(RenderContext, feedback)), \
    [resume] "i"(__builtin_offsetof(RenderContext, resume)), \
    [size] "i"(__builtin_offsetof(RenderContext, size)), \
    [group] "i"(4 * kRenderGroup), \
    [steps] "i"(8 * (kRenderGroup - 1))

// Whole groups, then single samples. The usual 24 samples are two groups.
// The rare single samples are behind the last jump of each renderer, so the
// usual path continues without another one.
constexpr int kRenderGroup = 12;

// Store one operator and go on to the next call.
#define FM1_R3_NEXT_1 \
    "r6 = r10  #\n\t" \
    "r7 = [r5+%[call]]\n\t" \
    "r3 = r8 - r12  #\n\t" \
    "r1 = [r5+%[target]]\n\t" \
    "r7 = r7 + 8  #\n\t" \
    "[r0+4] = r6\n\t" \
    "r1 = r1 + 4  #\n\t" \
    "r6 = [r5+%[end]]\n\t" \
    "r0 = r0 + 8  #\n\t" \
    "[r0+0] = r3\n\t" \
    "if (r7 == r6) goto 9f\n\t" \
    FM1_R3_START("goto") \
    "9:\n\t" \
    "rts"
// Store two operators, the second one in r14, r15 and r0.
#define FM1_R3_NEXT_2 \
    "r7 = r0  #\n\t" \
    "r5 = [sp+0]\n\t" \
    "r3 = r8 - r12  #\n\t" \
    "r0 = [sp+4]\n\t" \
    "sp += 12\n\t" \
    "r6 = r10  #\n\t" \
    "[r0+12] = r7\n\t" \
    "r4 = r14 - r15  #\n\t" \
    "[r0+0] = r3\n\t" \
    "r3 = r3  #\n\t" \
    "r7 = [r5+%[call]]\n\t" \
    "r3 = r3  #\n\t" \
    "r1 = [r5+%[target]]\n\t" \
    "r7 = r7 + 16  #\n\t" \
    "[r0+4] = r6\n\t" \
    "r1 = r1 + 8  #\n\t" \
    "r6 = [r5+%[end]]\n\t" \
    "r0 = r0 + 16  #\n\t" \
    "[r0+8] = r4\n\t" \
    "if (r7 == r6) goto 9f\n\t" \
    FM1_R3_START("goto") \
    "9:\n\t" \
    "rts"

// The first renderer calls through the remaining groups in tail position.
// Save the link register here even if the compiler inlines into a leaf.
__attribute__((always_inline)) inline void RenderCalls(
    Operator* ops, const float* targets, const RenderCall* call,
    RenderContext* context) {
  static_assert(
      sizeof(RenderCall) == 8 && sizeof(Operator) == 8 &&
      __builtin_offsetof(RenderCall, render_fn) == 0 &&
      __builtin_offsetof(RenderContext, bus) == 0 &&
      sizeof(RenderContext) <= 64 && kAmplitudeTarget == 6 &&
      kOperatorScale == 67108864.0f, "layout used by the assembly");
  register Operator* op __asm__("r0") = ops;
  register const float* target __asm__("r1") = targets;
  register RenderContext* c __asm__("r5") = context;
  register const RenderCall* first __asm__("r7") = call;
  __asm__ volatile(
      "[--sp] = rets\n\t"
      FM1_R3_START("call")
      "{rets} = [sp++]\n\t"
      : "+r"(op), "+r"(target), "+r"(c), "+r"(first)
      : FM1_R3_LAYOUT
      : "r2", "r3", "r4", "r6", "r8", "r9", "r10", "r11", "r12", "r13", "r14",
        "r15", "memory", "cc");
}

// An address is ready several cycles after its insert(). The renderers without
// feedback overlap consecutive samples to do useful work in between: while
// one sample is interpolated and scaled, the next one gets its phase. Each
// value is still the result of the same operations in the same order.
//
// With external modulation, r1 points to the next input. Start its
// conversion while finishing the previous sample, only after checking
// that the next input exists. r14 keeps the operator, r9 the offset.
#define FM1_R3_STEP(finish) \
    "r13 = utof(r6)  #\n\t" \
    "r0 = [r1++=4]\n\t" \
    "r8 = r12 + r8  #\n\t" \
    "r3 = [r4+4]\n\t" \
    "r6 = r0 + r9 (f)  #\n\t" \
    "r0 = [r4+0]\n\t" \
    "r3 = r3 * r13 (f)\n\t" \
    "r6 = ftou(r6) (trunc)\n\t" \
    "r3 = r3 + r0 (f)\n\t" \
    "r6 <<= 6\n\t" \
    finish("r6 = r6 + r8\n\t" "r7_r6 <<= 9\n\t" \
           "r4 <= insert(r7, p:3, l:9)\n\t") \
    FM1_R3_ADVANCE0 FM1_R3_STORE("r3") "\n\t"
#define FM1_R3_WRITE(between) \
    "r3 = r3 * r10 (f)\n\t" \
    between
#define FM1_R3_MIX(between) \
    "r3 = r3 * r10 (f)  #\n\t" \
    "r0 = [r2+0]\n\t" \
    between \
    "r3 = r3 + r0 (f)\n\t"
// The first sample gets its phase before the loop and the last one is
// finished behind it. Of the 23 steps between them, one is separate. It is
// also the loop for unusual sizes.
#define FM1_R3_MODULATED(finish) \
    "r15 = r2 + r6  #\n\t" \
    "r3 = b[r7+%[input]] (u)\n\t" \
    "r14 = r0  #\n\t" \
    "r4 = [r5+%[pairs]]\n\t" \
    "r1 = [r5+r3<<2]\n\t" \
    "r15 = r15 + %[group] - 4\n\t" \
    "r9 = " FM1_R3_OFFSET "  #\n\t" \
    "r0 = [r1++=4]\n\t" \
    "r7 = r7\n\t" \
    "r6 = r0 + r9 (f)\n\t" \
    "r6 = ftou(r6) (trunc)\n\t" \
    "r6 <<= 6\n\t" \
    "r6 = r6 + r8\n\t" \
    "r7_r6 <<= 9\n\t" \
    "r4 <= insert(r7, p:3, l:9)\n\t" \
    "if (r2 == r15) goto 4f\n\t" \
    "3:\n\t" \
    FM1_R3_STEP(finish) \
    "r3 = r15 - r2\n\t" \
    "if (r3 != %[steps]) goto 5f\n\t" \
    "1:\n\t" \
    FM1_R3_11(FM1_R3_STEP(finish)) \
    "if (r2 != r15) goto 1b\n\t" \
    "4:\n\t" \
    "r13 = utof(r6)  #\n\t" \
    "r3 = [r4+4]\n\t" \
    "r8 = r12 + r8  #\n\t" \
    "r7 = [r4+0]\n\t" \
    "r3 = r3 * r13 (f)\n\t" \
    "r3 = r3 + r7 (f)\n\t" \
    finish(FM1_R3_ADVANCE0 "\n\t") \
    "r0 = r14" FM1_R3_STORE("r3") "\n\t" \
    FM1_R3_NEXT_1 "\n" \
    "5:\n\t" \
    "if (r3 == 0) goto 4b\n\t" \
    "goto 3b"

// Without modulation. r9 and r8 are the phase of the next sample, r13 and r12
// its increment. r14, r4 and r7 are the fraction of a sample, its table entry
// and the value found there.
#define FM1_R3_FREE_STEP(finish) \
    "r8 = r12 + r8  #\n\t" \
    "r3 = [r4+4]\n\t" \
    "r9 = r9 + r13 + c\n\t" \
    FM1_R3_FREE_NEXT \
    "r3 = r3 * r14 (f)\n\t" \
    finish \
    "r14 = utof(r8)  #\n\t" \
    "r7 = [r4+0]\n\t" \
    FM1_R3_ADVANCE0 FM1_R3_STORE("r3") "\n\t"
#define FM1_R3_FREE_WRITE \
    "r3 = r3 + r7 (f)\n\t" \
    "r3 = r3 * r10 (f)\n\t"
#define FM1_R3_FREE_MIX \
    "r3 = r3 + r7 (f)  #\n\t" \
    "r6 = [r2+0]\n\t" \
    "r3 = r3 * r10 (f)\n\t" \
    "r3 = r3 + r6 (f)\n\t"
#define FM1_R3_FREE(finish) \
    "r15 = r2 + r6  #\n\t" \
    "r4 = [r5+%[pairs]]\n\t" \
    "r9_r8 <<= 9\n\t" \
    FM1_R3_FREE_NEXT \
    "r13_r12 <<= 9\n\t" \
    "r14 = utof(r8)  #\n\t" \
    "r7 = [r4+0]\n\t" \
    "if (r2 > r15) goto 2f\n\t" \
    "1:\n\t" \
    FM1_R3_FREE_STEP(finish) FM1_R3_11(FM1_R3_FREE_STEP(finish)) \
    "if (r2 <= r15) goto 1b\n\t" \
    "2:\n\t" \
    "r15 = r15 + %[group]\n\t" \
    "if (r2 != r15) goto 3f\n\t" \
    "4:\n\t" \
    "r9_r8 >>= 9\n\t" \
    "r13_r12 >>= 9\n\t" \
    FM1_R3_NEXT_1 "\n" \
    "3:\n\t" \
    FM1_R3_FREE_STEP(finish) \
    "if (r2 != r15) goto 3b\n\t" \
    "goto 4b"

// A second operator: phase r14, increment r15, amplitude r0.
// Load it. The increment of its amplitude is in r13 or r1.
#define FM1_R3_LOAD_SECOND(d, filler) \
    "r8 = r8  #\n\t" \
    "r7 = [r1+4]\n\t" \
    "r8 = r8  #\n\t" \
    "r4 = [r0+8]\n\t" \
    "r15 = r7  #\n\t" \
    "r1 = [r1+28]\n\t" \
    "r14 = r4 + r7  #\n\t" \
    "r0 = [r0+12]\n\t" \
    filler "  #\n\t" \
    "r7 = [r5+%[scale]]\n\t" \
    d " = r1 - r0 (f)  #\n\t" \
    "r4 = [r5+%[pairs]]\n\t"

// The feedback index is (older + newer) * 2^(depth - 9), converted like any
// other modulation. Overwrite the older sample to avoid moving the other one:
// they are in r0 and r1. r14 is the scale and r9 the offset.
#define FM1_R3_FEEDBACK(filler, pair) \
    "r3 = r1 + r0 (f)\n\t" \
    "r3 = r3 * r14 (f)" pair "\n\t" \
    FM1_R3_MODULATE("r3", "r9", "r8", "") \
    FM1_R3_LOOKUP("r8", "r12", filler)
#define FM1_R3_FEEDBACK_WRITE(f, filler, pair) \
    FM1_R3_FEEDBACK(filler, pair) \
    "r7 = r3 + r7 (f)\n\t" \
    f " = r7 * r10 (f)\n\t"
#define FM1_R3_FEEDBACK_MIX(f, filler, pair) \
    FM1_R3_FEEDBACK(filler, pair) \
    "r7 = r3 + r7 (f)" FM1_R3_LOAD_BUS "\n\t" \
    f " = r7 * r10 (f)\n\t" \
    "r7 = r3 + " f " (f)\n\t"
#define FM1_R3_FEEDBACK_PAIR(sample, x0, x1) \
    sample("r1", FM1_R3_ADVANCE0, FM1_R3_STORE(x1)) \
    sample("r0", FM1_R3_ADVANCE0, FM1_R3_STORE(x0))
#define FM1_R3_FEEDBACK_START \
    "r13 = r0  #\n\t" \
    "r3 = [r5+%[feedback]]\n\t" \
    "r15 = r2 + r6  #\n\t" \
    "r6 = [r5+%[feedback_scale]]\n\t" \
    "r9 = " FM1_R3_OFFSET "  #\n\t" \
    "r1 = [r3+4]\n\t"
#define FM1_R3_FEEDBACK_RUN(sample, x0, x1) \
    "r14 = r6  #\n\t" \
    "r0 = [r3+0]\n\t" \
    "r7 = r7  #\n\t" \
    "r4 = [r5+%[pairs]]\n\t" \
    "if (r2 > r15) goto 2f\n\t" \
    "1:\n\t" \
    sample("r1", FM1_R3_IDLE, "") \
    sample("r0", FM1_R3_ADVANCE0, FM1_R3_STORE(x0)) \
    FM1_R3_5(FM1_R3_FEEDBACK_PAIR(sample, x0, x1)) \
    FM1_R3_ADVANCE0 FM1_R3_STORE(x1) "\n\t" \
    "if (r2 <= r15) goto 1b\n\t" \
    "2:\n\t" \
    "r15 = r15 + %[group]\n\t" \
    "if (r2 != r15) goto 3f\n\t" \
    "4:\n\t" \
    "r3 = [r5+%[feedback]]\n\t" \
    "r6 = r10\n\t" \
    "[r3+0] = r0\n\t" \
    "r0 = r13  #\n\t" \
    "[r3+4] = r1\n\t" \
    FM1_R3_NEXT_1 "\n" \
    "3:\n\t" \
    sample("r1", FM1_R3_IDLE, "") \
    FM1_R3_ADVANCE0 FM1_R3_STORE(x0) "\n\t" \
    "r3 = r0\n\t" \
    "r0 = r1\n\t" \
    "r1 = r3\n\t" \
    "if (r2 != r15) goto 3b\n\t" \
    "goto 4b"

// A renderer of n operators. SixOpEngine supplies two staggered halves.
// Standalone calls can also have an odd number of samples.
template<int n, int modulation_source, bool additive>
void RenderOperators();
template<int n, int modulation_source, bool additive>
void RenderOperatorBlock();

#if defined(FM1_DEVICE)
#define FM1_R3_AUDIO_RAM __attribute__((section(".ram_audio.fm1_plaits")))
#else
#define FM1_R3_AUDIO_RAM
#endif
#define FM1_R3_RENDERER(section, ...) \
    template<> section __attribute__((naked)) inline void __VA_ARGS__()

// Keep the original eight callbacks in audio RAM. The optional
// feedforward cascades run directly from flash.
FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, -2, false>) {
  __asm__(FM1_R3_MODULATED(FM1_R3_WRITE) :: FM1_R3_LAYOUT);
}

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, -2, true>) {
  __asm__(FM1_R3_MODULATED(FM1_R3_MIX) :: FM1_R3_LAYOUT);
}

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, -1, false>) {
  __asm__(FM1_R3_FREE(FM1_R3_FREE_WRITE) :: FM1_R3_LAYOUT);
}

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, -1, true>) {
  __asm__(FM1_R3_FREE(FM1_R3_FREE_MIX) :: FM1_R3_LAYOUT);
}

// Without feedback this is the renderer above, which goes on to the call
// below. Resume after storing the feedback state. No algorithm ends with an
// operator that writes to its bus.
FM1_R3_RENDERER(, RenderOperatorBlock<0, 0, false>) {
  __asm__(
      "r7 = [r5+%[resume]]\n\t"
      "r3 = [r5+%[feedback]]\n\t"
      "r2 = b[r7+%[bus]] (u)\n\t"
      "r7 = r7 + 8\n\t"
      "r2 = [r5+r2<<2]\n\t"
      "r4 = r4  #\n\t"
      "[r5+%[call]] = r7\n\t"
      "r2 = r2 + r6\n\t"
      "r4 = [r7+0]\n\t"
      "r7 = b[r7+%[bus]] (u)\n\t"
      "r6 = [r2+44]\n\t"
      "r2 = [r2+40]\n\t"
      "[r3+0] = r6\n\t"
      "[r3+4] = r2\n\t"
      "r2 = [r5+r7<<2]\n\t"
      "r6 = [r5+%[last]]\n\t"
      "r7 = [r5+%[call]]\n\t"
      "goto r4"
      :: FM1_R3_LAYOUT);
}
constexpr RenderCall kStoreFeedback = {
    &RenderOperatorBlock<0, 0, false>, 0, 0, 0, 0 };

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, 0, false>) {
  __asm__(
      FM1_R3_FEEDBACK_START
      "ifs (r6 < 0) goto 7f\n\t"
      FM1_R3_FEEDBACK_RUN(FM1_R3_FEEDBACK_WRITE, "r1", "r0") "\n"
      "7:\n\t"
      "r3 = %[store]\n\t"
      "r4 = %[render]\n\t"
      "r3 = r3 - 8  #\n\t"
      "[r5+%[resume]] = r7\n\t"
      "r6 = [r5+%[last]]\n\t"
      "[r5+%[call]] = r3\n\t"
      "goto r4"
      :: FM1_R3_LAYOUT, [store] "i"(&kStoreFeedback),
         [render] "i"(&RenderOperators<1, -1, false>));
}

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<1, 0, true>) {
  __asm__(
      FM1_R3_FEEDBACK_START
      FM1_R3_FEEDBACK_RUN(FM1_R3_FEEDBACK_MIX, "r7", "r7")
      :: FM1_R3_LAYOUT);
}

// The second operator finishes a sample while the first one starts the next.
// r5 is the fraction and r3 also the next modulation.
FM1_R3_RENDERER(, RenderOperatorBlock<2, -2, true>) {
// The first operator, from its modulation in r3 to its table entry.
#define FM1_R3_A(base, slope, mul, add) \
    "r6 = r3 + r9 (f)" base "\n\t" \
    "r6 = ftou(r6) (trunc)" slope "\n\t" \
    "r6 <<= 6\n\t" \
    mul \
    "r6 = r6 + r8\n\t" \
    add \
    "r7_r6 <<= 9\n\t" \
    "r4 <= insert(r7, p:3, l:9)\n\t"
// The end of a sample of the second operator, between two parts of the
// first one.
#define FM1_R3_B(fraction, phase) \
    "r3 = r3 * r0 (f)  #\n\t" \
    "r7 = [r2+0]\n\t" \
    fraction "\n\t" \
    "r3 = r3 + r7 (f)\n\t" \
    phase "\n\t" \
    FM1_R3_ADVANCE("r0", "r13") FM1_R3_STORE("r3") "\n\t"
#define FM1_R3_FRACTION "r5 = utof(r6)"
#define FM1_R3_PHASE "r8 = r12 + r8  #\n\tr7 = [r4+4]"
// The end of a sample of the first one, up to the second one's table entry.
// Keep the end in r5 until we know there is another modulation to read.
#define FM1_R3_C(phase) \
    phase "  #\n\t" \
    "r3 = [r4+0]\n\t" \
    "r7 = r7 * r5 (f)\n\t" \
    "r3 = r3 + r7 (f)\n\t" \
    "r3 = r3 * r10 (f)\n\t" \
    "r6 = r3 + r9 (f)  #\n\t" \
    "r5 = [sp+8]\n\t" \
    "r6 = ftou(r6) (trunc)\n\t" \
    "r6 <<= 6\n\t" \
    "r6 = r6 + r14\n\t" \
    "r7_r6 <<= 9\n\t" \
    "r4 <= insert(r7, p:3, l:9)\n\t"
#define FM1_R3_S \
    FM1_R3_ADVANCE0 "  #\n\t" \
    "r3 = [r1++=4]\n\t" \
    FM1_R3_FRACTION "\n\t" \
    FM1_R3_A("  #\n\tr7 = [r4+0]", "  #\n\tr3 = [r4+4]", \
             "r3 = r3 * r5 (f)\n\t", "r3 = r3 + r7 (f)\n\t") \
    FM1_R3_B(FM1_R3_FRACTION, FM1_R3_PHASE) \
    FM1_R3_C("r14 = r15 + r14")
  __asm__(
      "sp += -12\n\t"
      "r6 = r2 + r6  #\n\t"
      "r3 = b[r7+%[input]] (u)\n\t"
      "r6 = r6 + %[group] - 4  #\n\t"
      "[sp+0] = r5\n\t"
      "r9 = " FM1_R3_OFFSET "  #\n\t"
      "[sp+4] = r0\n\t"
      "r3 = [r5+r3<<2]\n\t"
      FM1_R3_LOAD_SECOND("r13", "r10 = r10")
      "r1 = r3  #\n\t"
      "[sp+8] = r6\n\t"
      "r13 = r13 * r7 (f)  #\n\t"
      "r3 = [r1++=4]\n\t"
      "r7 = r7\n\t"
      FM1_R3_A("", "", "", "")
      FM1_R3_FRACTION "\n\t"
      FM1_R3_PHASE "\n\t"
      FM1_R3_C("r6 = r6")
      "if (r2 == r5) goto 4f\n\t"
      "3:\n\t"
      FM1_R3_S
      "r7 = r5 - r2\n\t"
      "if (r7 != %[steps]) goto 5f\n\t"
      "1:\n\t"
      FM1_R3_11(FM1_R3_S)
      "if (r2 != r5) goto 1b\n\t"
      "4:\n\t"
      "r5 = utof(r6)  #\n\t"
      "r7 = [r4+0]\n\t"
      "r14 = r15 + r14  #\n\t"
      "r3 = [r4+4]\n\t"
      FM1_R3_ADVANCE0 "\n\t"
      "r3 = r3 * r5 (f)\n\t"
      "r3 = r3 + r7 (f)\n\t"
      FM1_R3_B("r6 = r6", "r6 = r6")
      FM1_R3_NEXT_2 "\n"
      "5:\n\t"
      "if (r7 == 0) goto 4b\n\t"
      "goto 3b"
      :: FM1_R3_LAYOUT);
#undef FM1_R3_S
#undef FM1_R3_A
#undef FM1_R3_B
#undef FM1_R3_C
#undef FM1_R3_FRACTION
#undef FM1_R3_PHASE
}

// r4 and r7 are the next table entry of the first operator and its slope. Each
// step leaves the start of the last group in r6.
FM1_R3_RENDERER(, RenderOperatorBlock<2, -1, true>) {
#define FM1_R3_S \
    "r6 = utof(r8)  #\n\t" \
    "r3 = [r4+0]\n\t" \
    "r7 = r7 * r6 (f)\n\t" \
    "r3 = r3 + r7 (f)\n\t" \
    "r3 = r3 * r10 (f)\n\t" \
    "r6 = r3 + r5 (f)\n\t" \
    "r6 = ftou(r6) (trunc)\n\t" \
    "r6 <<= 6\n\t" \
    "r6 = r6 + r14\n\t" \
    "r7_r6 <<= 9\n\t" \
    "r4 <= insert(r7, p:3, l:9)\n\t" \
    "r6 = utof(r6)\n\t" \
    FM1_R3_ADVANCE0 "\n\t" \
    "r14 = r15 + r14  #\n\t" \
    "r3 = [r4+4]\n\t" \
    "r8 = r12 + r8  #\n\t" \
    "r7 = [r4+0]\n\t" \
    "r9 = r9 + r13 + c\n\t" \
    FM1_R3_FREE_NEXT \
    "r3 = r3 * r6 (f)\n\t" \
    "r3 = r3 + r7 (f)  #\n\t" \
    "r7 = [r2+0]\n\t" \
    "r3 = r3 * r0 (f)  #\n\t" \
    "r6 = [sp+8]\n\t" \
    "r3 = r3 + r7 (f)  #\n\t" \
    "r7 = [r4+4]\n\t" \
    FM1_R3_ADVANCE("r0", "r1") FM1_R3_STORE("r3") "\n\t"
  __asm__(
      "sp += -12\n\t"
      "r6 = r2 + r6  #\n\t"
      "[sp+0] = r5\n\t"
      "r9_r8 <<= 9\n\t"
      "r13_r12 <<= 9\n\t"
      "r3 = r6  #\n\t"
      "[sp+4] = r0\n\t"
      FM1_R3_LOAD_SECOND("r1", "r10 = r10")
      "r5 = " FM1_R3_OFFSET "  #\n\t"
      "[sp+8] = r3\n\t"
      FM1_R3_FREE_NEXT
      "r1 = r1 * r7 (f)\n\t"
      "r3 = r3  #\n\t"
      "r7 = [r4+4]\n\t"
      "if (r2 > r6) goto 2f\n\t"
      "1:\n\t"
      FM1_R3_S FM1_R3_11(FM1_R3_S)
      "if (r2 <= r6) goto 1b\n\t"
      "2:\n\t"
      "r6 = r6 + %[group]\n\t"
      "if (r2 != r6) goto 3f\n\t"
      "4:\n\t"
      "r9_r8 >>= 9\n\t"
      "r13_r12 >>= 9\n\t"
      FM1_R3_NEXT_2 "\n"
      "3:\n\t"
      FM1_R3_S
      "r6 = r6 + %[group]\n\t"
      "if (r2 != r6) goto 3b\n\t"
      "goto 4b"
      :: FM1_R3_LAYOUT);
#undef FM1_R3_S
}

// Feedback loops around two or three operators, in three rare algorithms.
struct OperatorRun {
  __attribute__((always_inline)) inline void Load(
      Operator* op, const float* target, float scale) {
    __builtin_memcpy(&frequency, target, sizeof frequency);
    // Hold the phase of the next sample.
    phase = op->phase + frequency;
    amplitude = op->amplitude;
    const float delta = target[kAmplitudeTarget] - amplitude;
    amplitude_increment = delta * scale;
  }
  __attribute__((always_inline)) inline void Store(Operator* op) const {
    op->phase = phase - frequency;
    op->amplitude = amplitude;
  }
  uint32_t frequency;
  uint32_t phase;
  float amplitude;
  float amplitude_increment;
};

__attribute__((always_inline)) inline float RenderInner(
    OperatorRun& r, uint32_t word) {
  register uint32_t x __asm__("r6") = word;
  register float y __asm__("r7");
  register float s __asm__("r3");
  register const float* pairs __asm__("r4") = fm1_sine_pairs;
  __asm__(FM1_R3_LOOKUP("%[phase]", "%[step]", FM1_R3_IDLE)
          "r7 = r3 + r7 (f)\n\t"
          "r7 = r7 * %[a] (f)\n\t"
          FM1_R3_ADVANCE("%[a]", "%[d]")
      : "+&r"(x), "=&r"(y), "=&r"(s), "+&r"(pairs),
        [phase] "+&r"(r.phase), [a] "+&r"(r.amplitude)
      : [step] "r"(r.frequency), [d] "r"(r.amplitude_increment)
      : "memory", "cc");
  return y;
}

__attribute__((always_inline)) inline uint32_t Modulate(
    const OperatorRun& r, float sample, float offset) {
  register uint32_t word __asm__("r6");
  __asm__(FM1_R3_MODULATE("%[x]", "%[offset]", "%[phase]", "")
      : "=&r"(word)
      : [x] "r"(sample), [phase] "r"(r.phase), [offset] "r"(offset) : "cc");
  return word;
}

template<int n>
FM1_R3_AUDIO_RAM __attribute__((noinline)) void RenderLoop(
    Operator* ops, const float* targets, float* out,
    const RenderContext* context) {
  OperatorRun r0, r1, r2;
  const float s = context->scale;
  r0.Load(&ops[0], &targets[0], s);
  r1.Load(&ops[1], &targets[1], s);
  if (n > 2) r2.Load(&ops[2], &targets[2], s);
  const float offset = 32.0f * kOperatorScale;
  const float feedback_scale = context->feedback_scale;
  float* const end = out + context->size;
  float newer = context->feedback[0];
  float older = context->feedback[1];
  do {
    float sum = older + newer;
    __asm__("" : "+r"(sum));
    sum *= feedback_scale;
    __asm__("" : "+r"(sum));
    uint32_t word = Modulate(r0, sum, offset);
    word = Modulate(r1, RenderInner(r0, word), offset);
    if (n > 2) word = Modulate(r2, RenderInner(r1, word), offset);
    older = newer;
    newer = RenderInner(n > 2 ? r2 : r1, word);
    *out++ += newer;
  } while (out != end);
  context->feedback[0] = newer;
  context->feedback[1] = older;
  r0.Store(&ops[0]);
  r1.Store(&ops[1]);
  if (n > 2) r2.Store(&ops[2]);
}

// It is a C++ function, and keeps the registers r5 and r13.
#define FM1_R3_LOOP \
    "[--sp] = rets\n\t" \
    "r13 = r0\n\t" \
    "r3 = r5\n\t" \
    "r4 = %[loop]\n\t" \
    "call r4\n\t" \
    "{rets} = [sp++]\n\t" \
    "r7 = [r5+%[call]]\n\t" \
    "r1 = [r5+%[target]]\n\t" \
    "r6 = [r5+%[end]]\n\t" \
    "r7 = r7 + 8 * %[n]\n\t" \
    "r1 = r1 + 4 * %[n]\n\t" \
    "r0 = r13 + 8 * %[n]\n\t" \
    "if (r7 == r6) goto 9f\n\t" \
    FM1_R3_START("goto") \
    "9:\n\t" \
    "rts"

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<2, 1, true>) {
  __asm__(FM1_R3_LOOP :: FM1_R3_LAYOUT, [n] "i"(2), [loop] "i"(&RenderLoop<2>));
}

FM1_R3_RENDERER(FM1_R3_AUDIO_RAM, RenderOperators<3, 2, true>) {
  __asm__(FM1_R3_LOOP :: FM1_R3_LAYOUT, [n] "i"(3), [loop] "i"(&RenderLoop<3>));
}

#undef FM1_R3_LOOKUP
#undef FM1_R3_ADVANCE
#undef FM1_R3_ADVANCE0
#undef FM1_R3_IDLE
#undef FM1_R3_FREE_NEXT
#undef FM1_R3_MODULATE
#undef FM1_R3_OFFSET
#undef FM1_R3_STORE
#undef FM1_R3_LOAD_BUS
#undef FM1_R3_2
#undef FM1_R3_5
#undef FM1_R3_11
#undef FM1_R3_START
#undef FM1_R3_LAYOUT
#undef FM1_R3_NEXT_1
#undef FM1_R3_NEXT_2
#undef FM1_R3_STEP
#undef FM1_R3_WRITE
#undef FM1_R3_MIX
#undef FM1_R3_MODULATED
#undef FM1_R3_FREE_STEP
#undef FM1_R3_FREE_WRITE
#undef FM1_R3_FREE_MIX
#undef FM1_R3_FREE
#undef FM1_R3_LOAD_SECOND
#undef FM1_R3_FEEDBACK
#undef FM1_R3_FEEDBACK_WRITE
#undef FM1_R3_FEEDBACK_MIX
#undef FM1_R3_FEEDBACK_PAIR
#undef FM1_R3_FEEDBACK_START
#undef FM1_R3_FEEDBACK_RUN
#undef FM1_R3_AUDIO_RAM
#undef FM1_R3_RENDERER
#undef FM1_R3_LOOP

#else

typedef void (*RenderFn)(
    Operator* ops,
    const float* f,
    const float* a,
    float* fb_state,
    int fb_amount,
    const float* modulation,
    float* out,
    size_t size);

// Per-operator run state as scalar members so the compiler keeps phase and
// amplitude in registers in the sample loop (the former local arrays stayed in
// memory on the device). Same operations in the same order as before.
struct OperatorRun {
  __attribute__((always_inline)) inline void Load(
      Operator* op, float f, float a, float scale) {
    // Voice supplies a finite frequency here. R3 can cap it with
    // one native minimum before converting to the phase increment.
    frequency = static_cast<uint32_t>(
        FiniteMin(f, 0.5f * kFrequencyScale) * (4294967296.0f / kFrequencyScale));
    phase = op->phase;
    amplitude = op->amplitude;
    // A finite envelope level compared to a nonzero limit has
    // the same minimum under both R3 and ordered C++ comparisons.
    const float delta = FiniteMin(a, 4.0f) * kOperatorScale - amplitude;
    amplitude_increment = delta * scale;
  }
  __attribute__((always_inline)) inline void Store(Operator* op) const {
    op->phase = phase;
    op->amplitude = amplitude;
  }
  __attribute__((always_inline)) inline float Step(float pm, bool keep_phase_word) {
    phase += frequency;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t p = phase + (static_cast<uint32_t>(pm + 32.0f * kOperatorScale) << 6);
    if (keep_phase_word) __asm__("" : "+r"(p));
    // Give the R3 register allocator the interpolated sample before
    // multiplying by the ramp. This limits spills in the cascades.
    const float sample = SinePhaseWord(p);
    __asm__("" : : "r"(sample));
    pm = sample * amplitude;
#else
    pm = SinePM(phase, pm, keep_phase_word) * amplitude;
#endif
    {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang fp reassociate(off)
#endif
      amplitude += amplitude_increment;
    }
    return pm;
  }
  uint32_t frequency;
  uint32_t phase;
  float amplitude;
  float amplitude_increment;
};

template<int n, int modulation_source, bool additive>
__attribute__((always_inline)) inline void RenderOperatorBlock(
    Operator* ops,
    const float* f,
    const float* a,
    float* fb_state,
    int fb_amount,
    const float* modulation,
    float* out,
    size_t size) {
  static_assert(n >= 1 && n <= 3, "RenderOperators supports 1 to 3 operators");
  float previous_0, previous_1;
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    previous_0 = fb_state[0];
    previous_1 = fb_state[1];
  }

  OperatorRun r0, r1, r2;
  const float s = 1.0f / float(size);
  r0.Load(&ops[0], f[0], a[0], s);
  if (n > 1) r1.Load(&ops[1], f[1], a[1], s);
  if (n > 2) r2.Load(&ops[2], f[2], a[2], s);
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // DX feedback depth is 0 (off) or 1..7. For a nonzero depth,
  // (1 << depth) / 512 is exactly 2^(depth - 9).
  const uint32_t scale_bits = fb_amount
      ? (118u + static_cast<uint32_t>(fb_amount)) << 23 : 0u;
  float fb_scale;
  __builtin_memcpy(&fb_scale, &scale_bits, sizeof fb_scale);
  constexpr bool paired = n == 1 || (n == 2 && modulation_source < 0);
#else
  const float fb_scale = fb_amount ? float(1 << fb_amount) / 512.0f : 0.0f;
  constexpr bool paired = false;
#endif
  auto render_sample = [&](bool first) __attribute__((always_inline)) {
    float pm = 0.0f;
    if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
      pm = (previous_0 + previous_1) * fb_scale;
    } else if (modulation_source == Operator::MODULATION_SOURCE_EXTERNAL) {
      pm = *modulation++;
    }
    pm = r0.Step(pm, modulation_source != Operator::MODULATION_SOURCE_NONE);
    if (modulation_source == 0) {
      previous_1 = previous_0;
      previous_0 = pm;
    }
    if (n > 1) {
      pm = r1.Step(pm, true);
      if (modulation_source == 1) {
        previous_1 = previous_0;
        previous_0 = pm;
      }
    }
    if (n > 2) {
      pm = r2.Step(pm, true);
      if (modulation_source == 2) {
        previous_1 = previous_0;
        previous_0 = pm;
      }
    }
    if (additive) {
      *out++ += pm;
    } else {
      *out++ = pm;
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (paired && first) {
      // Keep one running phase and post-incremented pointers instead
      // of parallel induction variables that spill the R3 registers.
      __asm__("" : "+r"(r0.phase));
      __asm__("" : "+r"(out));
      if (modulation_source == Operator::MODULATION_SOURCE_EXTERNAL) {
        __asm__("" : "+r"(modulation));
      }
    }
#endif
  };
  // The usual 24 samples fill three groups of eight. Keep the feedback
  // renderers at four to limit audio RAM usage. For a short first group,
  // enter the same loop with just the remainder left to render.
  if (paired && size) {
    float* const end = out + size;
    constexpr bool wide = modulation_source < 0;
    if (__builtin_expect((size & (wide ? 7 : 3)) != 0, 0)) {
      if (wide && (size & 4)) {
        if ((size & 3) == 1) goto last_5;
        if (size & 1) goto last_7;
        if (size & 2) goto last_6;
        goto last_4;
      }
      if ((size & 3) == 1) goto last_1;
      if (size & 1) goto last_3;
      goto last_2;
    }
    do {
      if (wide) {
        render_sample(true);
      last_7:
        render_sample(true);
      last_6:
        render_sample(true);
      last_5:
        render_sample(true);
      }
    last_4:
      render_sample(true);
    last_3:
      render_sample(true);
    last_2:
      render_sample(true);
    last_1:
      render_sample(false);
    } while (out != end);
  } else {
    while (size--) render_sample(false);
  }
  r0.Store(&ops[0]);
  if (n > 1) r1.Store(&ops[1]);
  if (n > 2) r2.Store(&ops[2]);
  
  if (modulation_source >= Operator::MODULATION_SOURCE_FEEDBACK) {
    fb_state[0] = previous_0;
    fb_state[1] = previous_1;
  }
}

// Keep the original eight callbacks in audio RAM. The optional
// feedforward cascades use the same body directly from flash.
template<int n, int modulation_source, bool additive>
#if defined(FM1_DEVICE)
__attribute__((section(".ram_audio.fm1_plaits")))
#endif
void RenderOperators(
    Operator* ops,
    const float* f,
    const float* a,
    float* fb_state,
    int fb_amount,
    const float* modulation,
    float* out,
    size_t size) {
  RenderOperatorBlock<n, modulation_source, additive>(
      ops, f, a, fb_state, fb_amount, modulation, out, size);
}

#endif

#ifndef FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
#define FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH 0
#endif
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH && !FM1_FM_R3_KERNELS
/* This helper is valid only for the SixOp engine's internally allocated,
 * disjoint operator/output/state buffers and its overwrite renderer.
 * Unusual block sizes and states take the original callback. */
inline bool FeedbackZeroMagnitudeAtMost(float value, uint32_t limit) {
  uint32_t bits;
  __builtin_memcpy(&bits, &value, sizeof bits);
  return (bits & 0x7fffffffu) <= limit;
}
__attribute__((always_inline)) inline bool TryRenderFeedbackZero(
    Operator* op, const float* f, const float* a,
    float* feedback, float* out, size_t size) {
  constexpr float limit = 0.5f * kFrequencyScale;
  uint32_t frequency_bits, limit_bits;
  __builtin_memcpy(&limit_bits, &limit, sizeof limit_bits);
  __builtin_memcpy(&frequency_bits, f, sizeof frequency_bits);
  if (size != 24u || frequency_bits > limit_bits ||
      !FeedbackZeroMagnitudeAtMost(feedback[0], kOperatorLimitBits) ||
      !FeedbackZeroMagnitudeAtMost(feedback[1], kOperatorLimitBits) ||
      !FeedbackZeroMagnitudeAtMost(op->amplitude, kOperatorLimitBits) ||
      !FeedbackZeroMagnitudeAtMost(*a, 0x40800000u)) return false;
  /* This call crosses the target XIP/RAM boundary; a volatile function
   * pointer forces an absolute indirect call on PI32V2. */
  RenderFn volatile no_mod = &RenderOperators<1, Operator::MODULATION_SOURCE_NONE, false>;
  no_mod(op, f, a, feedback, 0, NULL, out, size);
  /* This is the unadded pm value, exactly what the feedback renderer saves. */
  feedback[0] = out[size - 1u];
  feedback[1] = out[size - 2u];
  return true;
}
#endif

}  // namespace fm
  
}  // namespace plaits

#endif  // PLAITS_DSP_FM_OPERATOR_H_
