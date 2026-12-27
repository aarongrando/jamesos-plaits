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
// Classic 2-op FM found in Braids, Rings and Elements.

#include "plaits/dsp/engine/fm_engine.h"

#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/dsp/downsampler/4x_downsampler.h"

namespace plaits {

using namespace stmlib;


#if FM1_PLAITS_SINE_PAIRS
#define FM1_FM_R3_KERNEL 1
#else
#define FM1_FM_R3_KERNEL 0
#endif

#if FM1_FM_R3_KERNEL

// The oversampled loop for R3. A short load or store costs nothing beside
// an arithmetic instruction, while the compiler's indexed table loads each
// need an issue slot. This is the same arithmetic in the same order as
// RenderRun below, with every memory access of a frame issued that way. No
// loaded word or new address is used by the next instruction.
//
// Resident registers, where a frame has four oversamples:
//   r4 aligned sine pairs, r7 2^31, r13 feedback sample
// Carriers:
//   r15 1.0 (FREQUENCY), r5 feedback, r6 0.05, r8 modulator phase,
//   r9 modulator increment, r10 carrier phase, r11 carrier increment,
//   r12 amount
// Sub oscillator and both FIRs:
//   r14,r15,r5,r6 FIR, r8 sub phase, r9 tail, r10 head, r11 step, r12 amount
// r0-r3 hold temporaries, and the stack everything else.
#define FM1_FM_S0 "[sp+0]"
#define FM1_FM_S1 "[sp+4]"
#define FM1_FM_S2 "[sp+8]"
#define FM1_FM_S3 "[sp+12]"
#define FM1_FM_FRAMES "[sp+16]"
#define FM1_FM_CARRIER_PHASE "[sp+20]"
#define FM1_FM_MODULATOR_PHASE "[sp+24]"
#define FM1_FM_SUB_PHASE "[sp+28]"
#define FM1_FM_CARRIER_STEP "[sp+32]"
#define FM1_FM_MODULATOR_STEP "[sp+36]"
#define FM1_FM_AMOUNT_PM "[sp+40]"
#define FM1_FM_FEEDBACK_PM "[sp+44]"
#define FM1_FM_SUB_PM "[sp+48]"
#define FM1_FM_SUB_STEP "[sp+52]"
#define FM1_FM_SUB_FRAME "[sp+56]"
#define FM1_FM_FIR0 "[sp+60]"
#define FM1_FM_FIR1 "[sp+64]"
#define FM1_FM_FIR2 "[sp+68]"
#define FM1_FM_FIR3 "[sp+72]"
#define FM1_FM_POLE "[sp+76]"
#define FM1_FM_ONE "[sp+80]"
#define FM1_FM_CARRIER_FIR "[sp+84]"
#define FM1_FM_STATE "[sp+88]"
#define FM1_FM_OUT "[sp+92]"
#define FM1_FM_AUX "[sp+96]"
#define FM1_FM_HOLD "[sp+100]"
#define FM1_FM_LOCALS "104"
// Stack arguments, above the locals and twelve saved registers.
#define FM1_FM_RUNS "[sp+152]"
#define FM1_FM_SUB_FIR "[sp+156]"
#define FM1_FM_CARRIER_F "[sp+160]"
#define FM1_FM_CARRIER_F_STEP "[sp+164]"
#define FM1_FM_MODULATOR_F "[sp+168]"
#define FM1_FM_MODULATOR_F_STEP "[sp+172]"
#define FM1_FM_AMOUNT "[sp+176]"
#define FM1_FM_AMOUNT_STEP "[sp+180]"
#define FM1_FM_FEEDBACK "[sp+184]"
#define FM1_FM_FEEDBACK_STEP "[sp+188]"

#define FM1_FM_WITH(memory) "  #\n\t" memory "\n\t"
#define FM1_FM_LOAD(r, slot) FM1_FM_WITH(r " = " slot)
#define FM1_FM_SAVE(slot, r) FM1_FM_WITH(slot " = " r)
#define FM1_FM_NONE "\n\t"

// Fetch a sine into r0. r2 holds the low 23 bits shifted left nine,
// while the low nine bits of r3 select a pair in the aligned table.
// Advance an independent phase during the fetch. Where no independent
// work remains, a move lets the slope arrive before the multiply.
#define FM1_FM_ADVANCE_CARRIER "r10 = r10 + r11"
#define FM1_FM_ADVANCE_MOD "r8 = r8 + r9"
#define FM1_FM_NOP "r3 = r3"
#define FM1_FM_READ(advance, e, f) \
    advance FM1_FM_WITH("r1 = [r4+4]") \
    FM1_FM_NOP FM1_FM_WITH("r0 = [r4+0]") \
    "r1 = r1 * r2 (f)" e \
    "r0 = r0 + r1 (f)" f
#define FM1_FM_SINE(word, a, b, c, d, advance, e, f) \
    "r3 = " word " >> 23" a \
    "r4 <= insert(r3, p:3, l:9)" b \
    "r2 = " word " << 9" c \
    "r2 = utof(r2)" d \
    FM1_FM_READ(advance, e, f)
#define FM1_FM_SPLIT(b, d, advance, e) \
    "r3_r2 <<= 9\n\t" \
    "r4 <= insert(r3, p:3, l:9)" b \
    "r2 = utof(r2)" d \
    FM1_FM_READ(advance, e, FM1_FM_NONE)

// Each route advances the modulator in r8 and leaves its sample in r0.
#define FM1_FM_MODULATE_NONE(a, b, c, d, e, f, g) \
    a \
    FM1_FM_SINE("r8", b, c, d, e, FM1_FM_ADVANCE_CARRIER, f, g)
#define FM1_FM_MODULATE_PHASE(a, b, c, d, e, f, g, h) \
    "r0 = r13 * r5 (f)" a \
    "r0 = r0 + r7 (f)" b \
    "r0 = ftou(r0) (trunc)" c \
    d \
    "r0 = r0 << 6" e \
    "r2 = r0 + r8" f \
    FM1_FM_SPLIT(g, h, FM1_FM_ADVANCE_CARRIER, FM1_FM_NONE)
#define FM1_FM_MODULATE_FREQUENCY(a, b, c, d, e, f, g, h, i, j) \
    "r0 = r13 * r5 (f)" a \
    "r0 = r0 + r15 (f)" b \
    "r0 = r9 * r0 (f)" c \
    "r0 = ftou(r0) (trunc)" d \
    "r8 = r8 + r0" e \
    FM1_FM_SINE("r8", f, g, h, i, FM1_FM_ADVANCE_CARRIER, j, FM1_FM_NONE)

// The carrier for the modulator in r0, then the feedback filter.
#define FM1_FM_CARRIER(a, b, c) \
    "r0 = r0 * r12 (f)" a \
    "r0 = r0 + r7 (f)\n\t" \
    "r0 = ftou(r0) (trunc)\n\t" \
    "r0 = r0 << 6" b \
    "r2 = r0 + r10" c
#define FM1_FM_FEEDBACK_RESULT(sample, j) \
    "r1 = r0 - r13 (f)" FM1_FM_SAVE(sample, "r0") \
    "r13 += r1 * r6 (f)" j
#define FM1_FM_CARRIER_NEXT(sample, advance) \
    FM1_FM_CARRIER(FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE) \
    FM1_FM_SPLIT(FM1_FM_NONE, FM1_FM_NONE, advance, FM1_FM_NONE) \
    FM1_FM_FEEDBACK_RESULT(sample, FM1_FM_NONE)
// Both FIR histories advance, even when the caller reads only OUT.
#define FM1_FM_CARRIER_LAST \
    FM1_FM_CARRIER(FM1_FM_LOAD("r12", FM1_FM_S0), \
                   FM1_FM_SAVE(FM1_FM_CARRIER_PHASE, "r10"), \
                   FM1_FM_LOAD("r11", FM1_FM_SUB_STEP)) \
    "r3_r2 <<= 9\n\t" \
    "r4 <= insert(r3, p:3, l:9)" FM1_FM_LOAD("r10", FM1_FM_SUB_FIR) \
    "r2 = utof(r2)\n\t" \
    "r9 = r8 + r9" FM1_FM_WITH("r1 = [r4+4]") \
    "r8 = r8 + r11" FM1_FM_WITH("r0 = [r4+0]") \
    "r1 = r1 * r2 (f)" FM1_FM_SAVE(FM1_FM_SUB_PHASE, "r9") \
    "r0 = r0 + r1 (f)" FM1_FM_LOAD("r2", FM1_FM_SUB_PM) \
    FM1_FM_FEEDBACK_RESULT(FM1_FM_S3, FM1_FM_LOAD("r6", FM1_FM_FIR3))

// Form the next modulation in r3 while fetching the current sine.
// The index consumes just the bottom nine bits from the double shift.
#define FM1_FM_SUB_PHASE_WORD \
    "r0 = r3 + r7 (f)\n\t" \
    "r0 = ftou(r0) (trunc)\n\t" \
    "r0 = r0 << 6\n\t" \
    "r2 = r0 + r8\n\t"
#define FM1_FM_SUB(next) \
    FM1_FM_SUB_PHASE_WORD \
    "r3_r2 <<= 9\n\t" \
    "r4 <= insert(r3, p:3, l:9)" FM1_FM_LOAD("r3", next) \
    "r2 = utof(r2)\n\t" \
    "r8 = r8 + r11" FM1_FM_WITH("r1 = [r4+4]") \
    "r3 = r3 * r12 (f)" FM1_FM_WITH("r0 = [r4+0]") \
    "r1 = r1 * r2 (f)\n\t" \
    "r0 = r0 + r1 (f)\n\t"

// Four sub samples and their FIR, then the FIR of the four carriers. AUX is
// written before OUT, as in RenderRun. Hooks a and b load for the next frame.
#define FM1_FM_FINISH(label, a, b) \
    "r3 = r12 * r2 (f)" FM1_FM_LOAD("r12", FM1_FM_SUB_PM) \
    FM1_FM_SUB(FM1_FM_S1) \
    "r9 = r0 * r14 (f)\n\t" \
    "r10 += r0 * r6 (f)\n\t" \
    FM1_FM_SUB(FM1_FM_S2) \
    "r9 += r0 * r15 (f)\n\t" \
    "r10 += r0 * r5 (f)\n\t" \
    FM1_FM_SUB(FM1_FM_S3) \
    "r9 += r0 * r5 (f)\n\t" \
    "r10 += r0 * r15 (f)" FM1_FM_LOAD("r12", FM1_FM_S0) \
    FM1_FM_SUB_PHASE_WORD \
    "r3_r2 <<= 9\n\t" \
    "r4 <= insert(r3, p:3, l:9)" FM1_FM_LOAD("r8", FM1_FM_CARRIER_FIR) \
    "r2 = utof(r2)" FM1_FM_LOAD("r3", FM1_FM_S1) \
    "r8 += r12 * r6 (f)" FM1_FM_WITH("r1 = [r4+4]") \
    "r11 = r12 * r14 (f)" FM1_FM_WITH("r0 = [r4+0]") \
    "r1 = r1 * r2 (f)" FM1_FM_LOAD("r2", FM1_FM_AUX) \
    "r0 = r0 + r1 (f)\n\t" \
    "r1 = r0 * r14 (f)" FM1_FM_LOAD("r12", FM1_FM_S2) \
    "r1 = r10 + r1 (f)\n\t" \
    "r0 = r0 * r6 (f)" FM1_FM_WITH("[r2++=4] = r1") \
    "r10 = r9 + r0 (f)" FM1_FM_SAVE(FM1_FM_AUX, "r2") \
    "r11 += r3 * r15 (f)" FM1_FM_SAVE(FM1_FM_SUB_FIR, "r10") \
    "r8 += r3 * r5 (f)" FM1_FM_LOAD("r0", FM1_FM_S3) \
    "r8 += r12 * r15 (f)" FM1_FM_LOAD("r2", FM1_FM_OUT) \
    "r11 += r12 * r5 (f)" FM1_FM_LOAD("r1", FM1_FM_FRAMES) \
    "r3 = r0 * r14 (f)" a \
    "r3 = r8 + r3 (f)" b \
    "r11 += r0 * r6 (f)" FM1_FM_WITH("[r2++=4] = r3") \
    "if (--r1 != 0) goto " label "b\n\t"

// Render runs * frames samples. The controls advance before each run. The
// first four arguments are in r0 to r3 and the others on the stack.
__attribute__((naked, noinline)) static void RenderFrames(
    uint32_t* state, float* out, float* aux, size_t frames,
    size_t runs, float sub_fir,
    float carrier_f, float carrier_f_step,
    float modulator_f, float modulator_f_step,
    float amount, float amount_step,
    float feedback, float feedback_step) {
  __asm__(
      "[--sp] = {r15-r4}\n\t"
      "sp += -" FM1_FM_LOCALS "\n\t"
      "r7 = 0x4F000000" FM1_FM_SAVE(FM1_FM_HOLD, "r3")
      "r4 = 0x3F800000" FM1_FM_SAVE(FM1_FM_STATE, "r0")
      "r5 = %[fir]\n\t"
      FM1_FM_AUX " = r2\n\t"
      "r2 = r1" FM1_FM_WITH("r1 = [r0+0]")
      FM1_FM_ONE " = r4\n\t"
      "r3 = [r5+0]\n\t"
      "r4 = [r5+4]\n\t"
      "r6 = [r5+8]\n\t"
      "r5 = [r5+12]\n\t"
      FM1_FM_CARRIER_PHASE " = r1\n\t"
      FM1_FM_FIR0 " = r3\n\t"
      FM1_FM_FIR1 " = r4\n\t"
      FM1_FM_FIR2 " = r6\n\t"
      FM1_FM_FIR3 " = r5\n\t"
      "r3 = %[pole]\n\t"
      "r1 = [r0+4]\n\t"
      FM1_FM_POLE " = r3\n\t"
      FM1_FM_MODULATOR_PHASE " = r1\n\t"
      "r1 = [r0+8]\n\t"
      "r13 = [r0+28]\n\t"
      FM1_FM_SUB_PHASE " = r1\n\t"
      "r11 = [r0+36]\n\t"
      "r3 = 0x4C800000" FM1_FM_LOAD("r1", FM1_FM_RUNS)
      "r4 = 0x4B800000" FM1_FM_LOAD("r8", FM1_FM_CARRIER_F)
      "r9 = " FM1_FM_CARRIER_F_STEP "\n\t"
      "goto 6f\n"
      // The next run. r2 is OUT and r11 the carrier FIR from here on.
      "5:\n\t"
      "r3 = 0x4C800000" FM1_FM_LOAD("r1", FM1_FM_RUNS)
      "r4 = 0x4B800000" FM1_FM_LOAD("r8", FM1_FM_CARRIER_F)
      "r1 = r1 + -1" FM1_FM_LOAD("r9", FM1_FM_CARRIER_F_STEP)
      "if (r1 == 0) goto 9f\n"
      "6:\n\t"
      FM1_FM_RUNS " = r1\n\t"
      "r8 = r8 + r9 (f)" FM1_FM_LOAD("r12", FM1_FM_AMOUNT)
      "r9 = ftou(r8) (trunc)" FM1_FM_LOAD("r5", FM1_FM_AMOUNT_STEP)
      "r10 = r9 >> 1" FM1_FM_SAVE(FM1_FM_CARRIER_F, "r8")
      "r12 = r12 + r5 (f)" FM1_FM_SAVE(FM1_FM_CARRIER_STEP, "r9")
      "r9 = r10 << 2" FM1_FM_LOAD("r5", FM1_FM_FEEDBACK_STEP)
      "r3 = r12 * r3 (f)" FM1_FM_LOAD("r8", FM1_FM_FEEDBACK)
      "r12 = r12 * r4 (f)" FM1_FM_SAVE(FM1_FM_AMOUNT, "r12")
      "r8 = r8 + r5 (f)" FM1_FM_SAVE(FM1_FM_SUB_FRAME, "r9")
      FM1_FM_SUB_STEP " = r10\n\t"
      "r0 = r8 * r8 (f)" FM1_FM_LOAD("r9", FM1_FM_MODULATOR_F)
      "r6 = 0x32800000" FM1_FM_LOAD("r10", FM1_FM_MODULATOR_F_STEP)
      "r5 = r0 * r4 (f)" FM1_FM_SAVE(FM1_FM_AMOUNT_PM, "r3")
      "r9 = r9 + r10 (f)" FM1_FM_SAVE(FM1_FM_SUB_PM, "r12")
      FM1_FM_FEEDBACK " = r8\n\t"
      FM1_FM_MODULATOR_F " = r9\n\t"
      "r1 = " FM1_FM_HOLD "\n\t"
      // For |feedback| < 2^-13, even allowing a feedback sample up to 2,
      // the frequency multiplier changes by less than 2^-26 (half a step
      // below 1). The PM offset changes by less than 1 (half a step is 64).
      // Both round away. The filter still runs for later feedback changes.
      "r4 = %[pairs]\n\t"
      "iff (r0 < r6) goto 7f\n\t"
      "ifs (r8 < 0) goto 8f\n\t"

      // Phase feedback.
      "r9 = ftou(r9) (trunc)" FM1_FM_SAVE(FM1_FM_FEEDBACK_PM, "r5")
      FM1_FM_MODULATOR_STEP " = r9\n"
      "1:\n\t"
      FM1_FM_MODULATE_PHASE(
          FM1_FM_SAVE(FM1_FM_FRAMES, "r1"),
          FM1_FM_LOAD("r8", FM1_FM_MODULATOR_PHASE),
          FM1_FM_SAVE(FM1_FM_OUT, "r2"),
          "r8 = r8 + r9" FM1_FM_SAVE(FM1_FM_CARRIER_FIR, "r11"),
          FM1_FM_LOAD("r12", FM1_FM_AMOUNT_PM),
          FM1_FM_LOAD("r10", FM1_FM_CARRIER_PHASE),
          FM1_FM_LOAD("r11", FM1_FM_CARRIER_STEP),
          FM1_FM_LOAD("r6", FM1_FM_POLE))
      FM1_FM_CARRIER_NEXT(FM1_FM_S0, FM1_FM_ADVANCE_MOD)
#define FM1_FM_PHASE_NEXT \
      FM1_FM_MODULATE_PHASE( \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE)
      FM1_FM_PHASE_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S1, FM1_FM_ADVANCE_MOD)
      FM1_FM_PHASE_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S2, FM1_FM_ADVANCE_MOD)
      FM1_FM_MODULATE_PHASE(
          FM1_FM_LOAD("r14", FM1_FM_FIR0),
          FM1_FM_LOAD("r15", FM1_FM_FIR1),
          FM1_FM_LOAD("r5", FM1_FM_FIR2),
          "",
          FM1_FM_SAVE(FM1_FM_MODULATOR_PHASE, "r8"),
          FM1_FM_LOAD("r8", FM1_FM_SUB_PHASE),
          FM1_FM_LOAD("r9", FM1_FM_SUB_FRAME), FM1_FM_NONE)
      FM1_FM_CARRIER_LAST
      FM1_FM_FINISH("1",
          FM1_FM_LOAD("r5", FM1_FM_FEEDBACK_PM),
          FM1_FM_LOAD("r9", FM1_FM_MODULATOR_STEP))
      "goto 5b\n"

      // No feedback.
      "7:\n\t"
      "r9 = ftou(r9) (trunc)" FM1_FM_LOAD("r8", FM1_FM_MODULATOR_PHASE)
      FM1_FM_MODULATOR_STEP " = r9\n"
      "2:\n\t"
      FM1_FM_MODULATE_NONE(
          "r8 = r8 + r9" FM1_FM_SAVE(FM1_FM_CARRIER_FIR, "r11"),
          FM1_FM_LOAD("r11", FM1_FM_CARRIER_STEP),
          FM1_FM_SAVE(FM1_FM_FRAMES, "r1"),
          FM1_FM_SAVE(FM1_FM_OUT, "r2"),
          FM1_FM_LOAD("r10", FM1_FM_CARRIER_PHASE),
          FM1_FM_LOAD("r12", FM1_FM_AMOUNT_PM),
          FM1_FM_LOAD("r6", FM1_FM_POLE))
      FM1_FM_CARRIER_NEXT(FM1_FM_S0, FM1_FM_ADVANCE_MOD)
#define FM1_FM_PLAIN_NEXT \
      FM1_FM_MODULATE_NONE( \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE)
      FM1_FM_PLAIN_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S1, FM1_FM_ADVANCE_MOD)
      FM1_FM_PLAIN_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S2, FM1_FM_ADVANCE_MOD)
      FM1_FM_MODULATE_NONE(
          "",
          FM1_FM_SAVE(FM1_FM_MODULATOR_PHASE, "r8"),
          FM1_FM_LOAD("r14", FM1_FM_FIR0),
          FM1_FM_LOAD("r15", FM1_FM_FIR1),
          FM1_FM_LOAD("r5", FM1_FM_FIR2),
          FM1_FM_LOAD("r8", FM1_FM_SUB_PHASE),
          FM1_FM_LOAD("r9", FM1_FM_SUB_FRAME))
      FM1_FM_CARRIER_LAST
      FM1_FM_FINISH("2",
          FM1_FM_LOAD("r9", FM1_FM_MODULATOR_STEP),
          FM1_FM_LOAD("r8", FM1_FM_MODULATOR_PHASE))
      "goto 5b\n"

      // Frequency feedback.
      "8:\n\t"
      "r5 = 0x3F000000" FM1_FM_SAVE(FM1_FM_MODULATOR_STEP, "r9")
      "r5 = r0 * r5 (f)" FM1_FM_LOAD("r15", FM1_FM_ONE)
      FM1_FM_FEEDBACK_PM " = r5\n"
      "3:\n\t"
      FM1_FM_MODULATE_FREQUENCY(
          FM1_FM_LOAD("r9", FM1_FM_MODULATOR_STEP),
          FM1_FM_LOAD("r8", FM1_FM_MODULATOR_PHASE),
          FM1_FM_SAVE(FM1_FM_OUT, "r2"),
          FM1_FM_SAVE(FM1_FM_FRAMES, "r1"),
          FM1_FM_SAVE(FM1_FM_CARRIER_FIR, "r11"),
          FM1_FM_LOAD("r12", FM1_FM_AMOUNT_PM),
          FM1_FM_LOAD("r10", FM1_FM_CARRIER_PHASE),
          FM1_FM_LOAD("r11", FM1_FM_CARRIER_STEP),
          FM1_FM_LOAD("r6", FM1_FM_POLE),
          FM1_FM_NONE)
      FM1_FM_CARRIER_NEXT(FM1_FM_S0, FM1_FM_NOP)
#define FM1_FM_FREQUENCY_NEXT \
      FM1_FM_MODULATE_FREQUENCY( \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, \
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE)
      FM1_FM_FREQUENCY_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S1, FM1_FM_NOP)
      FM1_FM_FREQUENCY_NEXT
      FM1_FM_CARRIER_NEXT(FM1_FM_S2, FM1_FM_NOP)
      FM1_FM_MODULATE_FREQUENCY(
          FM1_FM_LOAD("r14", FM1_FM_FIR0),
          FM1_FM_LOAD("r15", FM1_FM_FIR1),
          FM1_FM_LOAD("r9", FM1_FM_SUB_FRAME),
          FM1_FM_LOAD("r5", FM1_FM_FIR2),
          FM1_FM_NONE,
          FM1_FM_SAVE(FM1_FM_MODULATOR_PHASE, "r8"),
          FM1_FM_NONE, FM1_FM_NONE, FM1_FM_NONE,
          FM1_FM_LOAD("r8", FM1_FM_SUB_PHASE))
      FM1_FM_CARRIER_LAST
      FM1_FM_FINISH("3",
          FM1_FM_LOAD("r5", FM1_FM_FEEDBACK_PM),
          FM1_FM_LOAD("r15", FM1_FM_ONE))
      "goto 5b\n"

      "9:\n\t"
      "r0 = " FM1_FM_STATE "\n\t"
      "r1 = " FM1_FM_CARRIER_PHASE "\n\t"
      "r2 = " FM1_FM_MODULATOR_PHASE "\n\t"
      "r3 = " FM1_FM_SUB_PHASE "\n\t"
      "[r0+0] = r1\n\t"
      "[r0+4] = r2\n\t"
      "[r0+8] = r3\n\t"
      "r1 = " FM1_FM_MODULATOR_F "\n\t"
      "r2 = " FM1_FM_AMOUNT "\n\t"
      "r3 = " FM1_FM_FEEDBACK "\n\t"
      "[r0+12] = r8\n\t"
      "[r0+16] = r1\n\t"
      "[r0+20] = r2\n\t"
      "[r0+24] = r3\n\t"
      "r1 = " FM1_FM_SUB_FIR "\n\t"
      "[r0+28] = r13\n\t"
      "[r0+36] = r11\n\t"
      "[r0+32] = r1\n\t"
      "sp += " FM1_FM_LOCALS "\n\t"
      "{r15-r4} = [sp++]\n\t"
      "rts"
      :: [pairs] "i"(fm1_sine_pairs),
         [fir] "i"(lut_4x_downsampler_fir),
         [pole] "i"(0x3D4CCCCD)
      : "memory", "cc");
}

#else  // !FM1_FM_R3_KERNEL

// SinePM with the phase-modulation argument already scaled: `pm_arg` is
// (pm + 32) * 2^26, i.e. what SinePM computes before converting to integer.
// Scaling by a power of two is exact, so callers fold it into their
// multiplicands (amount * 2^26 * modulator + 2^31 equals
// (amount * modulator + 32) * 2^26 bit for bit).
template<bool plain = false>
static inline __attribute__((always_inline)) float FmSine(
    uint32_t phase, float pm_arg) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  if (!plain) {
    // The bounded FM index and feedback keep pm_arg in [2^30, 2^32).
    // Its biased exponent is 157 or 158. Scaling by 64 puts the low
    // mantissa bit at bit 13 or 14, exactly the exponent's low nibble.
    // Higher bits including the implicit one wrap out of the word.
    uint32_t bits;
    __builtin_memcpy(&bits, &pm_arg, sizeof(bits));
    phase += bits << ((bits >> 23) & 15);
  }
#else
  phase += static_cast<uint32_t>(pm_arg) * 64u;
#endif
#if FM1_PLAITS_SINE_PAIRS
  // Split the phase word once. Keep the two table indices identical and
  // the unsigned fraction conversion independent of the indexed loads.
  // Finish the PM sum before the two shifts. Without PM there is no
  // sum to repeat, so let both shifts read the accumulator directly.
  if (!plain) __asm__("" : "+r"(phase));
  uint32_t integral = phase >> (32 - kSineLUTBits);
  uint32_t fraction = phase << kSineLUTBits;
  __asm__("" : "+r"(integral), "+r"(fraction));
  float fraction_bits;
  __asm__("%0 = utof(%1)" : "=r"(fraction_bits) : "r"(fraction));
  return lut_sine[integral] + fm1_sine_slopes[integral] * fraction_bits;
#else
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep the phase word intact for the two table lookups on R3.
  __asm__("" : "+r"(phase));
#endif
  return SinePhaseWord<true>(phase);
#endif
}

#endif  // FM1_FM_R3_KERNEL

// Interpolate frequencies in phase units. The power-of-two scale
// changes only the exponent for the bounded pitches and their ramps.
constexpr float kPhaseUnits = 4294967296.0f;

PLAITS_COLD_INIT_ATTR void FMEngine::Init(BufferAllocator* allocator) {
  steady = true;
  carrier_phase_ = 0;
  modulator_phase_ = 0;
  sub_phase_ = 0;
  // A new model shares storage with the previous engine. Neither FIR
  // has a previous group of oversamples on the first render.
  carrier_fir_ = sub_fir_ = 0.0f;

  previous_carrier_frequency_ = a0 * kPhaseUnits;
  previous_modulator_frequency_ = a0 * kPhaseUnits;
  previous_amount_ = 0.0f;
  previous_feedback_ = 0.0f;
  previous_sample_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void FMEngine::Reset() {
  
}

#if !FM1_FM_R3_KERNEL

struct FMControls {
  float amount_pm;
  float sub_pm;
  float modulator_step;
  float phase_feedback;
  float modulator_feedback_pm;
  uint32_t carrier_increment;
  uint32_t modulator_increment;
};

// Specialize both feedback routes for MAIN and MAIN+AUX. When feedback
// rounds away, share one loop and use a null AUX for MAIN alone.
template<FMEngine::Feedback route>
__attribute__((noinline)) void FMEngine::RenderRun(
    const FMControls& c, float* out, float* aux, size_t size) {
  // Oscillator state in locals: stores through out/aux may alias the float
  // member as far as the compiler knows, so keeping it in the object costs a
  // load and store per oversample.
  uint32_t carrier_phase = carrier_phase_;
  uint32_t modulator_phase = modulator_phase_;
  uint32_t sub_phase = sub_phase_;
  float previous_sample = previous_sample_;

  float carrier_head = carrier_fir_, carrier_tail = 0.0f;
  float sub_head = sub_fir_, sub_tail = 0.0f;
  auto accumulate = [](float& head, float& tail, size_t j, float sample)
      __attribute__((always_inline)) {
#if defined(__clang__) && __clang_major__ >= 12
#pragma clang fp reassociate(off)
#endif
    head += sample * lut_4x_downsampler_fir[3 - j];
    tail += sample * lut_4x_downsampler_fir[j];
  };

  const float kPmOffset = 2147483648.0f;  // 32 * 2^26
  static_assert(kOversampling == 4, "FM FIR has four ordered taps");
  const uint32_t carrier_increment = c.carrier_increment;
  const uint32_t modulator_increment = c.modulator_increment;
  const float amount_pm = c.amount_pm;
  const float sub_pm = c.sub_pm;
  const float modulator_step = c.modulator_step;
  const float phase_feedback = c.phase_feedback;
  const float modulator_feedback_pm = c.modulator_feedback_pm;
  do {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Finish the feedback update before starting the next four carriers.
    __asm__("" : "+r"(previous_sample));
#endif
    // Save the four carriers before either FIR. Only the carrier feeds
    // back, so the sub oscillator can run later without changing phase
    // or the order of the two sums.
    float samples[kOversampling];
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t j = 0; j < kOversampling; ++j) {
        modulator_phase += route == FREQUENCY
            ? static_cast<uint32_t>(
                  modulator_step * (1.0f + previous_sample * phase_feedback))
            : modulator_increment;
        carrier_phase += carrier_increment;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // Use each updated accumulator directly. Otherwise the unrolled
        // loop can recompute phase offsets separately for the sine lookups.
        __asm__("" : "+r"(carrier_phase), "+r"(modulator_phase));
#endif
        const float modulator = FmSine<route != PHASE>(
            modulator_phase, route == PHASE
                ? modulator_feedback_pm * previous_sample + kPmOffset
                : kPmOffset);
        const float carrier = FmSine(carrier_phase,
                                     amount_pm * modulator + kPmOffset);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        __asm__("" : : "r"(carrier));
        // Keep the feedback sample in the R3 accumulator. The difference
        // is evaluated before the ordered multiply and add at each step.
        const float delta = carrier - previous_sample;
        __asm__("%0 += %1 * %2 (f)" : "+r"(previous_sample)
            : "r"(delta), "r"(0.05f));
#else
        ONE_POLE(previous_sample, carrier, 0.05f);
#endif
        samples[j] = carrier;
      }
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t j = 0; j < kOversampling; ++j) {
      accumulate(carrier_head, carrier_tail, j, samples[j]);
    }
    const uint32_t sub_increment = carrier_increment >> 1;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Finish the carrier FIR before the sub lookups to limit spills.
    __asm__ volatile("" : "+r"(carrier_head), "+r"(carrier_tail),
                       "+r"(previous_sample));
#endif
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for (size_t j = 0; j < kOversampling; ++j) {
      sub_phase += sub_increment;
      const float sub = FmSine(sub_phase, sub_pm * samples[j] + kPmOffset);
      accumulate(sub_head, sub_tail, j, sub);
    }
    *aux++ = sub_head;
    *out++ = carrier_head;
    carrier_head = carrier_tail;
    sub_head = sub_tail;
    carrier_tail = sub_tail = 0.0f;
  } while (--size);
  carrier_phase_ = carrier_phase;
  modulator_phase_ = modulator_phase;
  sub_phase_ = sub_phase;
  previous_sample_ = previous_sample;
  carrier_fir_ = carrier_head;
  sub_fir_ = sub_head;
}

#endif  // !FM1_FM_R3_KERNEL

void FMEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  
  // 4x oversampling
  const float note = parameters.note - 24.0f;
  
  const float ratio = Interpolate(
      lut_fm_frequency_quantizer,
      parameters.harmonics,
      128.0f);
  
  float modulator_note = note + ratio;
  float target_modulator_frequency = NoteToFrequency(modulator_note);
  CONSTRAIN(target_modulator_frequency, 0.0f, 0.5f);

  // Reduce the maximum FM index for high pitched notes, to prevent aliasing.
  float hf_taming = 1.0f - (modulator_note - 72.0f) * 0.025f;
  CONSTRAIN(hf_taming, 0.0f, 1.0f);
  hf_taming *= hf_taming;
  
#if FM1_FM_R3_KERNEL
  if (!size) return;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Winvalid-offsetof"
  static_assert(
      __builtin_offsetof(FMEngine, carrier_fir_) ==
          __builtin_offsetof(FMEngine, carrier_phase_) + 36 &&
      __builtin_offsetof(FMEngine, previous_sample_) ==
          __builtin_offsetof(FMEngine, carrier_phase_) + 28,
      "RenderFrames addresses the ten words from carrier_phase_");
#pragma GCC diagnostic pop
  const float frames = static_cast<float>(size);
  const float carrier_step =
      (NoteToFrequency(note) * kPhaseUnits - previous_carrier_frequency_) /
      frames;
  const float modulator_step =
      (target_modulator_frequency * kPhaseUnits -
       previous_modulator_frequency_) / frames;
  const float amount_step =
      (2.0f * parameters.timbre * parameters.timbre * hf_taming -
       previous_amount_) / frames;
  const float feedback_step =
      (2.0f * parameters.morph - 1.0f - previous_feedback_) / frames;
  // A ramp whose first rounded step returns its stored value keeps it for
  // the whole block. Otherwise render each frame with its own controls.
  const auto holds = [](float value, float step)
      __attribute__((always_inline)) {
    float next = value + step;
    __asm__("" : "+r"(next));
    return value == next;
  };
  const bool held =
      holds(previous_carrier_frequency_, carrier_step) &&
      holds(previous_modulator_frequency_, modulator_step) &&
      holds(previous_amount_, amount_step) &&
      holds(previous_feedback_, feedback_step);
  RenderFrames(
      &carrier_phase_, out, aux, held ? size : 1, held ? 1 : size,
      sub_fir_,
      previous_carrier_frequency_, carrier_step,
      previous_modulator_frequency_, modulator_step,
      previous_amount_, amount_step,
      previous_feedback_, feedback_step);
#else
  ParameterInterpolator carrier_frequency(
      &previous_carrier_frequency_, NoteToFrequency(note) * kPhaseUnits, size);
  ParameterInterpolator modulator_frequency(
      &previous_modulator_frequency_,
      target_modulator_frequency * kPhaseUnits,
      size);
  ParameterInterpolator amount_modulation(
      &previous_amount_,
      2.0f * parameters.timbre * parameters.timbre * hf_taming,
      size);
  ParameterInterpolator feedback_modulation(
      &previous_feedback_, 2.0f * parameters.morph - 1.0f, size);
  
  const auto next_controls = [&](FMControls* c)
      __attribute__((always_inline)) {
    const float amount = amount_modulation.Next();
    const float feedback = feedback_modulation.Next();
    c->carrier_increment = static_cast<uint32_t>(carrier_frequency.Next());
    c->modulator_step = modulator_frequency.Next();
    c->modulator_increment = static_cast<uint32_t>(c->modulator_step);
    c->amount_pm = amount * 67108864.0f;
    c->sub_pm = amount * 16777216.0f;
    c->phase_feedback = 0.5f * feedback * feedback;
    c->modulator_feedback_pm = (0.25f * feedback * feedback) * 67108864.0f;
    return feedback < 0.0f;
  };
  // A ramp whose first rounded step returns its stored value keeps it for
  // the whole block. Otherwise render each frame with its own controls.
  const auto holds = [](float previous, float next)
      __attribute__((always_inline)) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    __asm__("" : "+r"(next));
#endif
    return previous == next;
  };
  const bool held =
      holds(previous_carrier_frequency_, carrier_frequency.subsample(1.0f)) &&
      holds(previous_modulator_frequency_,
            modulator_frequency.subsample(1.0f)) &&
      holds(previous_amount_, amount_modulation.subsample(1.0f)) &&
      holds(previous_feedback_, feedback_modulation.subsample(1.0f));
  // For |feedback| < 2^-13, even allowing |previous_sample| up to 2,
  // the frequency multiplier changes by less than 2^-26 (half a step
  // below 1). The PM offset changes by less than 1 (half a step is 64).
  // Both round away. Keep the filter running for later feedback changes.
  if (held && size && __builtin_fabsf(previous_feedback_) < 1.0f / 8192.0f) {
    FMControls c;
    next_controls(&c);
    RenderRun<NONE>(c, out, aux, size);
    return;
  }
  const size_t run = held ? size : 1;
  for (size_t i = 0; i < size; i += run) {
    FMControls c;
    if (next_controls(&c)) {
      RenderRun<FREQUENCY>(c, out + i, aux + i, run);
    } else {
      RenderRun<PHASE>(c, out + i, aux + i, run);
    }
  }
#endif
}

}  // namespace plaits
