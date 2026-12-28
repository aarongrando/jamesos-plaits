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
//
// Harmonic oscillator based on Chebyshev polynomials: harmonics 1 to 24 for
// MAIN, and the eight harmonics of the organ for AUX.
//
// Both banks use the same first twelve Chebyshev terms. Start the
// upper bank with the original two separate sine lookups.

#ifndef PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_

#include <stdint.h>

#include "stmlib/dsp/dsp.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/oscillator/sine_oscillator.h"

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Two samples per loop, scheduled for R3. Each # pairs an operation with a
// memory access. r0 and r3 reach the amplitudes, r1 and r2 hold an amplitude
// and its slope, r4 to r7 the sums, r8 and r9 twice the sines, and r10 to
// r13 the last two harmonics. The rest of the state is on the stack:
//   0 phase, 4 phase of the first sample, 8 pitch, 12 aux, 16 out,
//   20 sine table, 24 pitch step, 28 end of out, 32 the constants 512, 1,
//   12, 13, 128 and 0, 56 second amplitude pointer or, while
//   held, the last harmonic, 60 the constant 2^20, 64 the sine table less
//   the bits of 2^20.
// Two table reads, for both samples. r3 has clear index bits. Each entry
// of the table holds a sine and the rounded step to the next one.
#define FM1_HARMONIC_READ(x, y, m0, m1, m2, m3, m4) \
    "r1 = ftoi(" x ") (trunc)" m0 \
    "r2 = ftoi(" y ") (trunc)" m1 \
    "r14 = ftof(" x ") (trunc) #\nr4 = [sp+20]\n" \
    "r3 <= insert(r1, p:3, l:9)\n" \
    "r1 = r3 + r4\n" \
    "r3 <= insert(r2, p:3, l:9)\n" \
    "r2 = r3 + r4\n" \
    "r14 = " x " - r14 (f) #\nr5 = [r1+4]\n" \
    "r15 = ftof(" y ") (trunc) #\nr4 = [r1+0]\n" \
    "r15 = " y " - r15 (f) #\nr1 = [r2+4]\n" \
    "r14 = r14 * r5 (f) #\nr5 = [r2+0]\n" \
    "r15 = r15 * r1 (f)" m2 \
    x " = r4 + r14 (f)" m3 \
    y " = r5 + r15 (f)" m4
// The same reads for phases inside the table. They need no mask: with
// 2^20 added, the bits of a whole number end in eight times its value.
#define FM1_HARMONIC_READ_FIRST(gain, second) \
    "r14 = ftof(r10) (trunc) #\nr4 = [sp+60]\n" \
    "r15 = ftof(r11) (trunc) #\nr5 = [sp+64]\n" \
    "r1 = r14 + r4 (f) #\n[sp+4] = r10\n" \
    "r2 = r15 + r4 (f) #\n[sp+0] = r11\n" \
    "r1 = r1 + r5\n" \
    "r2 = r2 + r5\n" \
    "r14 = r10 - r14 (f) #\nr6 = [r1+4]\n" \
    "r15 = r11 - r15 (f) #\nr7 = [r2+4]\n" \
    "r14 = r14 * r6 (f) #\nr4 = [r1+0]\n" \
    "r15 = r15 * r7 (f) #\nr5 = [r2+0]\n" \
    "r10 = r4 + r14 (f) #\nr1 = [r0+" gain "]\n" \
    "r11 = r5 + r15 (f) #\nr2 = [r0+" second "]\n"
// Finish two samples of a held spectrum and step to the next phases.
#define FM1_HARMONIC_NEXT_PAIR \
    "r4 = r6 + r4 (f) #\nr13 = [sp+32]\n" \
    "r5 = r7 + r5 (f) #\nr2 = [sp+28]\n" \
    "r10 = r15 + r14 (f) #\n[r3++=4] = r4\n" \
    "r11 = r10 + r14 (f) #\n[r3++=4] = r5\n" \
    "if (r3 == r2) goto .Lend%=\n"
// One harmonic of a held spectrum, then the next recurrence.
#define FM1_HARMONIC_HELD(x, y, p, q, a, b, next) \
    "r14 = r8 * " x " (f)\n" \
    "r15 = " x " * r1 (f)\n" \
    p " = r14 - " p " (f)\n" \
    a " = " a " + r15 (f)\n" \
    "r15 = " y " * r1 (f) #\nr1 = [r0+" next "]\n" \
    "r14 = r9 * " y " (f)\n" \
    b " = " b " + r15 (f)\n" \
    q " = r14 - " q " (f)\n"
// The same, leaving the loop when this was the last audible harmonic.
#define FM1_HARMONIC_HELD_EXIT(x, y, p, q, n, next, more) \
    "r14 = " x " * r1 (f)\n" \
    "r15 = " y " * r1 (f) #\nr1 = [r0+" next "]\n" \
    "r4 = r4 + r14 (f) #\nr14 = [sp+8]\n" \
    "r5 = r5 + r15 (f) #\nr15 = [sp+0]\n" \
    "if (r2 == " n ") goto .Lharmonic%=\n" more \
    "r14 = r8 * " x " (f)\n" \
    "r15 = r9 * " y " (f)\n" \
    p " = r14 - " p " (f)\n" \
    q " = r15 - " q " (f)\n"
#define FM1_HARMONIC_HELD_BOTH(x, y, p, q, organ, next) \
    "r14 = r8 * " x " (f)\n" \
    "r15 = " x " * r1 (f) #\nr2 = [r0+" organ "]\n" \
    p " = r14 - " p " (f)\n" \
    "r6 = r6 + r15 (f)\n" \
    "r15 = " y " * r1 (f) #\nr1 = [r0+" next "]\n" \
    "r14 = " x " * r2 (f)\n" \
    "r7 = r7 + r15 (f)\n" \
    "r15 = r9 * " y " (f)\n" \
    "r4 = r4 + r14 (f)\n" \
    "r14 = " y " * r2 (f)\n" \
    q " = r15 - " q " (f)\n" \
    "r5 = r5 + r14 (f)\n"
// One harmonic of a ramp. Store its amplitude after both samples.
#define FM1_HARMONIC_RAMP(x, y, p, q, a, b, now, next, step) \
    "r14 = r8 * " x " (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    p " = r14 - " p " (f)\n" \
    "r15 = " x " * r1 (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    a " = " a " + r15 (f) #\n[" now "] = r1\n" \
    "r15 = " y " * r1 (f) #\nr1 = [" next "]\n" \
    "r14 = r9 * " y " (f) #\nr2 = [" step "]\n" \
    b " = " b " + r15 (f)\n" \
    q " = r14 - " q " (f)\n"
#define FM1_HARMONIC_RAMP_BOTH(x, y, p, q, now, organ, organ_step, next, step) \
    "r14 = r8 * " x " (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    p " = r14 - " p " (f)\n" \
    "r15 = " x " * r1 (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    "r6 = r6 + r15 (f) #\n[" now "] = r1\n" \
    "r15 = " y " * r1 (f) #\nr1 = [" organ "]\n" \
    "r14 = r9 * " y " (f) #\nr2 = [" organ_step "]\n" \
    "r7 = r7 + r15 (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    q " = r14 - " q " (f)\n" \
    "r15 = " x " * r1 (f)\n" \
    "r1 = r1 + r2 (f)\n" \
    "r4 = r4 + r15 (f) #\n[" organ "] = r1\n" \
    "r15 = " y " * r1 (f) #\nr1 = [" next "]\n" \
    "r5 = r5 + r15 (f) #\nr2 = [" step "]\n"
#endif
#define HARMONIC_INLINE inline __attribute__((always_inline))

namespace plaits {

const int kNumMainHarmonics = 24;
const int kNumOrganHarmonics = 8;
const int kNumHarmonics = kNumMainHarmonics + kNumOrganHarmonics;

#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
// Work on two samples together so each amplitude and slope is loaded
// only once. Each lane keeps the original order of the terms and sums.
template<bool ramp>
struct HarmonicSums {
  enum { kFrames = 2 };

  struct Group {
    float value[kFrames];
  };

  static HARMONIC_INLINE void Add(
      Group& sum, const Group& x, float* c, int i, bool first) {
#pragma clang fp reassociate(off)
    float a = c[ramp ? 2 * i : i];
    float inc = ramp ? c[2 * i + 1] : 0.0f;
    for (int j = 0; j < kFrames; ++j) {
      if (ramp) a += inc;
      const float product = x.value[j] * a;
      sum.value[j] = first ? product : sum.value[j] + product;
    }
    if (ramp) c[2 * i] = a;
  }

  template<bool low>
  static HARMONIC_INLINE void Bank(
      Group& sum, Group& organ, const Group& t, Group previous, Group current,
      float* c) {
#pragma clang fp reassociate(off)
    for (int i = 0; i < 12; ++i) {
      Add(sum, current, c, low ? i : i + 12, i == 0);
      // The organ uses harmonics 1, 2, 3, 4, 6, 8, 10 and 12.
      if (low && (i < 4 || (i & 1))) {
        Add(organ, current, c, 24 + (i < 4 ? i : (i + 3) / 2), i == 0);
      }
      Group next;
      for (int j = 0; j < kFrames; ++j) {
        next.value[j] = t.value[j] * current.value[j] - previous.value[j];
      }
      previous = current;
      current = next;
    }
  }
};
#endif

class HarmonicOscillator {
 public:
  HarmonicOscillator() { }
  ~HarmonicOscillator() { }

  // A new spectrum starts at the previous ramp's last sample. Its target
  // and slope are recalculated after AdditiveEngine::Reset.
  struct SavedState {
    float phase, frequency, amplitude[kNumHarmonics];
  };
  void SaveState(SavedState* dest) const {
    dest->phase = phase_;
    dest->frequency = frequency_;
    for (int i = 0; i < kNumHarmonics; ++i) dest->amplitude[i] = ramp_[2 * i];
  }
  void RestoreState(const SavedState& src) {
    phase_ = src.phase;
    frequency_ = src.frequency;
    for (int i = 0; i < kNumHarmonics; ++i) ramp_[2 * i] = src.amplitude[i];
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // One sine cycle. Each value is followed by the rounded step to the
  // next, which ReadCell would otherwise compute for every read.
  enum { kTableSize = 2 << kSineLUTBits };
  __attribute__((noinline)) void InitTable(float* table) {
#pragma clang fp reassociate(off)
    table_ = table;
    const float* source = lut_sine;
    float value = *source++;
    const float* end = source + kTableSize / 2;
#pragma clang loop unroll_count(8)
    do {
      const float next = *source++;
      *table++ = value;
      *table++ = next - value;
      value = next;
    } while (source != end);
  }
#endif

  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    pitch_ = 0.0f;
    for (int i = 0; i < kNumHarmonics; ++i) {
      ramp_[2 * i] = 0.0f;
    }
  }

  // The spectrum has harmonics 1 to 24, then 1, 2, 3, 4, 6, 8, 10 and 12 for
  // the organ, each to be multiplied by the scale of its bank. Write the
  // products to amplitudes, and ramp to them. skip has the bits of
  // ENGINE_SKIP_OUT and ENGINE_SKIP_AUX.
  HARMONIC_INLINE void Render(
      const float* spectrum,
      float main_scale,
      float organ_scale,
      float* amplitudes,
      float* out,
      float* aux,
      size_t size,
      uint8_t skip) {
    const float frames =
        SetRamps(spectrum, main_scale, organ_scale, amplitudes, size);
    float distance = pitch_ - frequency_;
    const float* table = SineTable();
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Read the table's address before the division, to have it ready after.
    __asm__("" : "+r"(distance), "+r"(table));
#endif
    const float step = distance / frames;
    RenderFrames<true>(ramp_, step, table, out, aux, size, skip);
  }

  // The two outputs share the attenuation of the lowest twelve partials.
  // While ramping, keep these gains in the held amplitudes buffer.
  __attribute__((noinline)) void SetFrequency(float frequency) {
    if (frequency >= 0.5f) frequency = 0.5f;
    pitch_ = frequency * static_cast<float>(kSineLUTSize);
    SetGains();
  }

  __attribute__((noinline)) void SetGains() {
#pragma clang fp reassociate(off)
    const float frequency = pitch_ * (1.0f / kSineLUTSize);
    float step = frequency * 2.0f;
#if PLAITS_INTERNAL_SAMPLE_RATE != 48000 && PLAITS_INTERNAL_SAMPLE_RATE != 44100
    step *= kSampleRate / 48000.0f;
#endif
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll_count(4)
#endif
    for (int i = 0; i < kNumMainHarmonics; ++i) {
      const float gain = 1.0f - step * static_cast<float>(i + 1);
#if PLAITS_INTERNAL_SAMPLE_RATE == 48000 || PLAITS_INTERNAL_SAMPLE_RATE == 44100
      target_[i] = FiniteMax(gain, 0.0f);
#else
      target_[i] = frequency * static_cast<float>(i + 1) >= 0.5f ? 0.0f : gain;
#endif
    }
    for (int i = 0; i < kNumOrganHarmonics; ++i) {
      target_[kNumMainHarmonics + i] = target_[i < 4 ? i : 2 * i - 3];
    }
  }

  // Rounding can leave a ramp a few ulps short of its target. Only
  // freeze the actual final values if another block cannot change them.
  // The pitch has to rest as well: a longer call then takes smaller steps.
  __attribute__((noinline)) bool Hold(const float* amplitudes) {
#pragma clang fp reassociate(off)
    const float step =
        (pitch_ - frequency_) / static_cast<float>(kBlockSize);
    if (frequency_ + step != frequency_) return false;
    for (int i = 0; i < kNumHarmonics; ++i) {
      const float a = ramp_[2 * i];
      const float target = amplitudes[i] * target_[i];
      const float step = (target - a) / static_cast<float>(kBlockSize);
      if (a + step != a) return false;
    }
    for (int i = 0; i < kNumHarmonics; ++i) {
      target_[i] = ramp_[2 * i];
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Zero amplitudes above the last audible harmonic only add zeros of
    // either sign to the upper sum. This changes no bit of the output. The
    // sum is either not zero, or zero and added to the lower sum, which is
    // never -0: with gains that are not negative, harmonics 1 and 2 below
    // zero put harmonic 3 above it, so one of the first three terms is not
    // -0. The slopes are unused until SetRamps replaces them.
    int last = kNumMainHarmonics;
    if (target_[0] >= 0.0f && target_[1] >= 0.0f && target_[2] >= 0.0f) {
      while (last > 12 && target_[last - 1] == 0.0f) --last;
    }
    last = last <= 12 ? 12 : last <= 18 ? 18 : last <= 22 ? 22 : 24;
    // Harmonics 1 and 2 are often silent too. An odd number asks to skip
    // them. Consecutive harmonics are never both zero, so with 11 and 12
    // audible the lower sum has a term that is not zero, and the zeros
    // before it change no bit. One audible band reaches both of them.
    if (last > 18 && target_[0] == 0.0f && target_[1] == 0.0f &&
        target_[10] > 1e-30f && target_[11] > 1e-30f) {
      ++last;
    }
    __builtin_memcpy(&ramp_[1], &last, sizeof(last));
#endif
    return true;
  }

  // Hold has found that neither the spectrum nor the pitch can move.
  HARMONIC_INLINE void RenderHeld(
      float* out, float* aux, size_t size, uint8_t skip) {
    RenderFrames<false>(target_, 0.0f, SineTable(), out, aux, size, skip);
  }

 private:
  // The loop for R3 reads its own table.
  HARMONIC_INLINE const float* SineTable() const {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    return table_;
#else
    return lut_sine;
#endif
  }

  // Returns the number of frames, converted.
  HARMONIC_INLINE float SetRamps(
      const float* spectrum, float main_scale, float organ_scale,
      float* amplitudes, size_t size) {
#pragma clang fp reassociate(off)
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    register const float* source __asm__("r0") = spectrum;
    register const float* gains __asm__("r1") = target_;
    register float* ramp __asm__("r2") = ramp_ + 16;
    register float* dest __asm__("r3") = amplitudes;
    register float scale __asm__("r8") = main_scale;
    register size_t count __asm__("r9") = size;
    register float frames __asm__("r9");
    register float last_scale __asm__("r12") = organ_scale;
    // Each pair starts with the spectrum in r4 and the gain in r5.
    // Only prefetch the next pair when another one follows.
    static_assert(kNumMainHarmonics == 24 && kNumOrganHarmonics == 8,
                  "R3 amplitude ramps");
#define FM1_HARMONIC_PAIR(last, next_last, now, end, source, gain) \
        "r4 = r4 * r8 (f) #\n" "r6 = [r0++=4]\n" \
        "r14 = r4 * r5 (f) #\n" "r7 = [r1++=4]\n" \
        "r6 = r6 * r8 (f) #\n" "r5 = [r2+" last "]\n" \
        "r15 = r6 * r7 (f) #\n" "[r3++=4] = r4\n" \
        "r14 = r14 - r5 (f) #\n" "r7 = [r2+" next_last "]\n" \
        "r14 = r14 / r9 (f) #\n" "[r3++=4] = r6\n" \
        "r15 = r15 - r7 (f)" source "\n" \
        "r7 = r15 / r9 (f)" gain "\n" \
        "[r2+" now "] = r14\n" \
        end "\n"
#define FM1_HARMONIC_SLOPES(last, next_last, now, end) \
        FM1_HARMONIC_PAIR(last, next_last, now, end, \
                          " #\nr4 = [r0++=4]", " #\nr5 = [r1++=4]")
#define FM1_HARMONIC_EIGHT \
        FM1_HARMONIC_SLOPES("-64", "-56", "-60", "[r2+-52] = r7") \
        FM1_HARMONIC_SLOPES("-48", "-40", "-44", "[r2+-36] = r7") \
        FM1_HARMONIC_SLOPES("-32", "-24", "-28", "[r2+-20] = r7") \
        FM1_HARMONIC_SLOPES("-16", "-8", "-12", "[r2+-4] = r7")
#define FM1_HARMONIC_SIX \
        FM1_HARMONIC_SLOPES("0", "8", "4", "[r2+12] = r7") \
        FM1_HARMONIC_SLOPES("16", "24", "20", "[r2+28] = r7") \
        FM1_HARMONIC_SLOPES("32", "40", "36", "[r2+44] = r7")
    __asm__ volatile(
        "r9 = utof(r9) #\n" "r4 = [r0++=4]\n"
        "r5 = [r1++=4]\n"
        FM1_HARMONIC_EIGHT
        FM1_HARMONIC_SIX
        FM1_HARMONIC_SLOPES("48", "56", "52",
                            "r2 = r2 + 128 #\n[r2+60] = r7")
        FM1_HARMONIC_EIGHT
        "r8 = r12\n"
        FM1_HARMONIC_SIX
        FM1_HARMONIC_PAIR("48", "56", "52", "[r2+60] = r7", "", "")
        : "+r"(source), "+r"(gains), "+r"(ramp), "+r"(dest), "+r"(scale),
          "=r"(frames)
        : "r"(count), "r"(last_scale)
        : "r4", "r5", "r6", "r7", "r14", "r15", "memory", "cc");
#undef FM1_HARMONIC_SIX
#undef FM1_HARMONIC_EIGHT
#undef FM1_HARMONIC_SLOPES
#undef FM1_HARMONIC_PAIR
#else
    const float frames = static_cast<float>(size);
    for (int i = 0; i < kNumHarmonics; ++i) {
      const float value =
          spectrum[i] * (i < kNumMainHarmonics ? main_scale : organ_scale);
      amplitudes[i] = value;
      ramp_[2 * i + 1] = (value * target_[i] - ramp_[2 * i]) / frames;
    }
#endif
    return frames;
  }

  template<bool ramp>
  HARMONIC_INLINE void RenderFrames(
      float* c, float step, const float* table, float* out, float* aux,
      size_t size, uint8_t skip) {
#pragma clang fp reassociate(off)
    // Rendering in pairs is faster even if the caller reads one output.
    // With a shared buffer the skipped output could overwrite the other.
    if (__builtin_expect(size && !(size & 1) &&
                         (__builtin_expect(out != aux, 1) || !skip), 1)) {
      RenderPairs<ramp>(c, step, table, out, aux, size);
    } else {
      RenderRest(c, ramp, step, out, aux, size, skip);
    }
  }

  // Render individual samples for odd sizes or a shared output buffer.
  __attribute__((noinline, minsize)) void RenderRest(
      float* c, bool ramp, float step, float* out, float* aux, size_t size,
      uint8_t skip) {
#pragma clang fp reassociate(off)
    const float kCycle = kSineLUTSize;
    const int stride = ramp ? 2 : 1;
    while (size--) {
      frequency_ += step;
      phase_ += frequency_;
      if (phase_ >= kCycle) phase_ -= kCycle;
      if (ramp) {
        for (int i = 0; i < kNumHarmonics; ++i) c[2 * i] += c[2 * i + 1];
      }
      const float one = phase_;
      float previous = 1.0f;
      float current = ReadCell(one);
      const float t = 2.0f * current;
      float low = 0.0f, sum = 0.0f, organ = 0.0f;
      for (int i = 0; i < kNumMainHarmonics; ++i) {
        if (i == 12) {
          low = sum;
          current = ReadCell(one * 13.0f);
          previous = ReadCell(one * 12.0f + 0.25f * kSineLUTSize);
        }
        const float product = current * c[i * stride];
        sum = i == 0 || i == 12 ? product : sum + product;
        // The organ uses harmonics 1, 2, 3, 4, 6, 8, 10 and 12.
        if (i < 4 || (i < 12 && (i & 1))) {
          const int j = kNumMainHarmonics + (i < 4 ? i : (i + 3) / 2);
          const float product = current * c[j * stride];
          organ = i ? organ + product : product;
        }
        const float next = t * current - previous;
        previous = current;
        current = next;
      }
      if (!(skip & ENGINE_SKIP_OUT)) *out = low + sum;
      if (!(skip & ENGINE_SKIP_AUX)) *aux = organ;
      ++out;
      ++aux;
    }
  }

  template<bool ramp>
  HARMONIC_INLINE void RenderPairs(
      float* c, float pitch_step, const float* sine, float* out, float* aux,
      size_t size) {
#pragma clang fp reassociate(off)
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    register float* amplitudes __asm__("r0") = c + 16;
    register float* end __asm__("r1") = out + size;
    register float* organ __asm__("r2") = aux;
    register float* main __asm__("r3") = out;
    register const float* table __asm__("r4") = sine;
    register float phase __asm__("r10") = phase_;
    register float pitch __asm__("r14") = frequency_;
    // The held loop takes the number of its last harmonic instead of a step.
    register float step __asm__("r15") = ramp ? pitch_step : ramp_[1];
    // The pitch is never negative, so the second phase tells whether
    // either one wraps. Form 12.0f (0x41400000) from the bits of 512.0f,
    // and 13.0f by setting mantissa bit 20, while saving two pointers.
#define FM1_HARMONIC_LOOP(last, body) \
        "sp += -68\n" \
        "r6 = 0x44000000 #\n" "[sp+24] = r15\n" \
        last " #\n" "[sp+32] = r6\n" \
        "r7 = r6 - 0x2C00000 #\n" "[sp+12] = r2\n" \
        "r6 = r7 | 0x100000 #\n" "[sp+28] = r1\n" \
        "r7 = 0x3F800000 #\n" "[sp+40] = r7\n" \
        "r5 = 0x43000000 #\n" "[sp+56] = r5\n" \
        "r7 = 0x49800000 #\n" "[sp+36] = r7\n" \
        "r6 = 0 #\n" "[sp+44] = r6\n" \
        "r5 = r4 - r7 #\n" "[sp+48] = r5\n" \
        "[sp+60] = r7\n" \
        "[sp+64] = r5\n" \
        "[sp+52] = r6\n" \
        "[sp+20] = r4\n" \
        body \
        "goto .Ldone%=\n" \
        ".Lwrap%=:\n" \
        "iff (r10 < r13) goto .Lsecond%=\n" \
        "r10 = r10 - r13 (f)\n" \
        ".Lsecond%=:\n" \
        "r11 = r10 + r14 (f)\n" \
        "iff (r11 < r13) goto .Lread%=\n" \
        "r11 = r11 - r13 (f)\n" \
        "goto .Lread%=\n" \
        ".Ldone%=:\n" \
        "sp += 68\n"
    if (ramp) {
      // Store via r0 (ramp_ + 16) to avoid reloading this after the loop.
      static_assert(__builtin_offsetof(HarmonicOscillator, ramp_) ==
                        __builtin_offsetof(HarmonicOscillator, phase_) + 8 &&
                    __builtin_offsetof(HarmonicOscillator, ramp_) ==
                        __builtin_offsetof(HarmonicOscillator, frequency_) + 4,
                    "R3 Harmonic state offsets");
      __asm__ volatile(FM1_HARMONIC_LOOP("r5 = r0 + 128",
          ".Lharmonic%=:\n"
          "r14 = r14 + r15 (f) #\n[sp+16] = r3\n"
          "r10 = r10 + r14 (f) #\nr13 = [sp+32]\n"
          "r14 = r14 + r15 (f)\n"
          "r11 = r10 + r14 (f) #\n[sp+8] = r14\n"
          "iff (r11 >= r13) goto .Lwrap%=\n"
          ".Lread%=:\n"
          FM1_HARMONIC_READ_FIRST("-64", "-60")
          "r8 = r10 + r10 (f) #\nr3 = [sp+56]\n"
          "r1 = r1 + r2 (f) #\nr12 = [sp+36]\n"
          "r9 = r11 + r11 (f) #\nr13 = [sp+36]\n"
          "r6 = r10 * r1 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r14 = r8 * r10 (f)\n"
          "r7 = r11 * r1 (f) #\n[r0+-64] = r1\n"
          "r12 = r14 - r12 (f) #\nr1 = [r3+0]\n"
          "r14 = r9 * r11 (f) #\nr2 = [r3+4]\n"
          "r13 = r14 - r13 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r4 = r10 * r1 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r5 = r11 * r1 (f) #\n[r3+0] = r1\n"
          "r14 = r8 * r12 (f) #\nr1 = [r0+-56]\n"
          "r15 = r9 * r13 (f) #\nr2 = [r0+-52]\n"
          "r10 = r14 - r10 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r14 = r12 * r1 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r6 = r6 + r14 (f) #\n[r0+-56] = r1\n"
          "r14 = r13 * r1 (f) #\nr1 = [r3+8]\n"
          "r11 = r15 - r11 (f) #\nr2 = [r3+12]\n"
          "r7 = r7 + r14 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r14 = r12 * r1 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r4 = r4 + r14 (f) #\n[r3+8] = r1\n"
          "r14 = r13 * r1 (f) #\nr1 = [r0+-48]\n"
          "r5 = r5 + r14 (f) #\nr2 = [r0+-44]\n"
          FM1_HARMONIC_RAMP_BOTH("r10", "r11", "r12", "r13", "r0+-48", "r3+16", "r3+20", "r0+-40", "r0+-36")
          FM1_HARMONIC_RAMP_BOTH("r12", "r13", "r10", "r11", "r0+-40", "r3+24", "r3+28", "r0+-32", "r0+-28")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r6", "r7", "r0+-32", "r0+-24", "r0+-20")
          FM1_HARMONIC_RAMP_BOTH("r12", "r13", "r10", "r11", "r0+-24", "r3+32", "r3+36", "r0+-16", "r0+-12")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r6", "r7", "r0+-16", "r0+-8", "r0+-4")
          FM1_HARMONIC_RAMP_BOTH("r12", "r13", "r10", "r11", "r0+-8", "r3+40", "r3+44", "r0+0", "r0+4")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r6", "r7", "r0+0", "r0+8", "r0+12")
          FM1_HARMONIC_RAMP_BOTH("r12", "r13", "r10", "r11", "r0+8", "r3+48", "r3+52", "r0+16", "r0+20")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r6", "r7", "r0+16", "r0+24", "r0+28")
          "r1 = r1 + r2 (f) #\nr10 = [sp+4]\n"
          "r14 = r12 * r1 (f) #\nr11 = [sp+44]\n"
          "r1 = r1 + r2 (f)\n"
          "r6 = r6 + r14 (f) #\n[r0+24] = r1\n"
          "r15 = r13 * r1 (f) #\nr1 = [r3+56]\n"
          "r7 = r7 + r15 (f) #\nr2 = [r3+60]\n"
          "r10 = r10 * r11 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r14 = r12 * r1 (f)\n"
          "r1 = r1 + r2 (f) #\nr12 = [sp+4]\n"
          "r4 = r4 + r14 (f) #\n[r3+56] = r1\n"
          "r15 = r13 * r1 (f) #\nr13 = [sp+0]\n"
          "r5 = r5 + r15 (f) #\nr14 = [sp+40]\n"
          "r11 = r13 * r11 (f) #\nr15 = [sp+48]\n"
          "r12 = r12 * r14 (f) #\nr1 = [sp+12]\n"
          "r13 = r13 * r14 (f) #\nr3 = [sp+52]\n"
          "r12 = r12 + r15 (f) #\n[r1++=4] = r4\n"
          "r13 = r13 + r15 (f) #\n[r1++=4] = r5\n"
          FM1_HARMONIC_READ("r10", "r11", "#\n[sp+12] = r1\n", "\n", "\n", "\n", "\n")
          FM1_HARMONIC_READ("r12", "r13", "\n", "\n", "#\nr3 = [sp+56]\n", "#\nr1 = [r0+32]\n", "#\nr2 = [r0+36]\n")
          "r14 = r8 * r10 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r12 = r14 - r12 (f)\n"
          "r4 = r10 * r1 (f)\n"
          "r1 = r1 + r2 (f)\n"
          "r14 = r9 * r11 (f) #\n[r0+32] = r1\n"
          "r5 = r11 * r1 (f) #\nr1 = [r0+40]\n"
          "r13 = r14 - r13 (f) #\nr2 = [r0+44]\n"
          FM1_HARMONIC_RAMP("r12", "r13", "r10", "r11", "r4", "r5", "r0+40", "r0+48", "r0+52")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r4", "r5", "r0+48", "r0+56", "r0+60")
          FM1_HARMONIC_RAMP("r12", "r13", "r10", "r11", "r4", "r5", "r0+56", "r3+-64", "r3+-60")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r4", "r5", "r3+-64", "r3+-56", "r3+-52")
          FM1_HARMONIC_RAMP("r12", "r13", "r10", "r11", "r4", "r5", "r3+-56", "r3+-48", "r3+-44")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r4", "r5", "r3+-48", "r3+-40", "r3+-36")
          FM1_HARMONIC_RAMP("r12", "r13", "r10", "r11", "r4", "r5", "r3+-40", "r3+-32", "r3+-28")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r4", "r5", "r3+-32", "r3+-24", "r3+-20")
          FM1_HARMONIC_RAMP("r12", "r13", "r10", "r11", "r4", "r5", "r3+-24", "r3+-16", "r3+-12")
          FM1_HARMONIC_RAMP("r10", "r11", "r12", "r13", "r4", "r5", "r3+-16", "r3+-8", "r3+-4")
          "r1 = r1 + r2 (f) #\nr15 = [sp+24]\n"
          "r12 = r12 * r1 (f) #\nr10 = [sp+0]\n"
          "r1 = r1 + r2 (f) #\nr14 = [sp+8]\n"
          "r4 = r4 + r12 (f) #\n[r3+-8] = r1\n"
          "r13 = r13 * r1 (f) #\nr1 = [sp+16]\n"
          "r4 = r6 + r4 (f) #\nr2 = [sp+28]\n"
          "r5 = r5 + r13 (f)\n"
          "r5 = r7 + r5 (f) #\n[r1+0] = r4\n"
          "r3 = r1 + 8 #\n[r1+4] = r5\n"
          "if (r3 != r2) goto .Lharmonic%=\n"
          )
          "[r0+-72] = r10\n"
          "[r0+-68] = r14\n"
          : "+r"(end), "+r"(organ), "+r"(main), "+r"(table), "+r"(phase),
            "+r"(pitch), "+r"(step)
          : "r"(amplitudes)
          : "r5", "r6", "r7", "r8", "r9", "r11", "r12", "r13", "memory", "cc");
      return;
    } else {
      // The pitch rests, so r14 is constant. Each pass first completes the
      // two samples of the previous one. This lets every exit from the upper
      // harmonics return to the same place. Each of them leaves the pitch in
      // r14 and the phase in r15.
      __asm__ volatile(FM1_HARMONIC_LOOP("r5 = r15",
          "r15 = r10 #\n[sp+8] = r14\n"
          "r10 = r10 + r14 (f) #\nr13 = [sp+32]\n"
          "r11 = r10 + r14 (f)\n"
          "goto .Lstart%=\n"
          // The upper bank is silent. Its sum is a zero of either sign.
          ".Llow%=:\n"
          "r4 = 0 #\nr14 = [sp+8]\n"
          "r5 = 0 #\nr15 = [sp+0]\n"
          "r3 = [sp+16]\n"
          ".Lharmonic%=:\n"
          FM1_HARMONIC_NEXT_PAIR
          ".Lstart%=:\n"
          "iff (r11 >= r13) goto .Lwrap%=\n"
          ".Lread%=:\n"
          FM1_HARMONIC_READ_FIRST("-64", "32")
          "r8 = r10 + r10 (f) #\nr12 = [sp+36]\n"
          "r6 = r10 * r1 (f) #\nr13 = [sp+36]\n"
          "r9 = r11 + r11 (f) #\n[sp+16] = r3\n"
          "r14 = r8 * r10 (f) #\nr3 = [sp+52]\n"
          "r7 = r11 * r1 (f) #\nr1 = [r0+-60]\n"
          "r15 = r9 * r11 (f)\n"
          "r12 = r14 - r12 (f)\n"
          "r4 = r10 * r2 (f)\n"
          "r13 = r15 - r13 (f)\n"
          "r5 = r11 * r2 (f)\n"
          FM1_HARMONIC_HELD_BOTH("r12", "r13", "r10", "r11", "36", "-56")
          FM1_HARMONIC_HELD_BOTH("r10", "r11", "r12", "r13", "40", "-52")
          ".Lfourth%=:\n"
          FM1_HARMONIC_HELD_BOTH("r12", "r13", "r10", "r11", "44", "-48")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r6", "r7", "-44")
          FM1_HARMONIC_HELD_BOTH("r12", "r13", "r10", "r11", "48", "-40")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r6", "r7", "-36")
          FM1_HARMONIC_HELD_BOTH("r12", "r13", "r10", "r11", "52", "-32")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r6", "r7", "-28")
          FM1_HARMONIC_HELD_BOTH("r12", "r13", "r10", "r11", "56", "-24")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r6", "r7", "-20")
          "r14 = r12 * r1 (f) #\nr2 = [r0+60]\n"
          "r15 = r13 * r1 (f) #\nr1 = [sp+12]\n"
          "r6 = r6 + r14 (f) #\nr10 = [sp+4]\n"
          "r14 = r12 * r2 (f) #\nr12 = [sp+40]\n"
          "r7 = r7 + r15 (f) #\nr11 = [sp+0]\n"
          "r15 = r13 * r2 (f) #\nr2 = [sp+56]\n"
          "r4 = r4 + r14 (f) #\nr13 = [sp+40]\n"
          "r5 = r5 + r15 (f) #\nr14 = [sp+44]\n"
          "r12 = r10 * r12 (f) #\n[r1++=4] = r4\n"
          "r13 = r11 * r13 (f) #\n[r1++=4] = r5\n"
          "r10 = r10 * r14 (f) #\nr15 = [sp+48]\n"
          "r11 = r11 * r14 (f) #\n[sp+12] = r1\n"
          "if (r2 == 12) goto .Llow%=\n"
          "r12 = r12 + r15 (f)\n"
          "r13 = r13 + r15 (f)\n"
          FM1_HARMONIC_READ("r10", "r11", "\n", "\n", "\n", "\n", "\n")
          FM1_HARMONIC_READ("r12", "r13", "\n", "\n", "#\nr3 = [sp+16]\n", "#\nr1 = [r0+-16]\n", "#\nr2 = [sp+56]\n")
          "r14 = r8 * r10 (f)\n"
          "r4 = r10 * r1 (f)\n"
          "r12 = r14 - r12 (f)\n"
          "r15 = r9 * r11 (f)\n"
          "r5 = r11 * r1 (f) #\nr1 = [r0+-12]\n"
          "r13 = r15 - r13 (f)\n"
          FM1_HARMONIC_HELD("r12", "r13", "r10", "r11", "r4", "r5", "-8")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r4", "r5", "-4")
          FM1_HARMONIC_HELD("r12", "r13", "r10", "r11", "r4", "r5", "0")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r4", "r5", "4")
          FM1_HARMONIC_HELD_EXIT("r12", "r13", "r10", "r11", "18", "8", "")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r4", "r5", "12")
          FM1_HARMONIC_HELD("r12", "r13", "r10", "r11", "r4", "r5", "16")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r4", "r5", "20")
          FM1_HARMONIC_HELD_EXIT("r12", "r13", "r10", "r11", "22", "24",
                                 "if (r2 == 23) goto .Lquiet%=\n")
          FM1_HARMONIC_HELD("r10", "r11", "r12", "r13", "r4", "r5", "28")
          "r12 = r12 * r1 (f)\n"
          "r13 = r13 * r1 (f) #\nr14 = [sp+8]\n"
          "r4 = r4 + r12 (f) #\nr15 = [sp+0]\n"
          "r5 = r5 + r13 (f)\n"
          "if (r2 == 24) goto .Lharmonic%=\n"
          // Harmonics 1 and 2 are silent. The organ still needs them. A
          // wrapped phase takes the usual path, which adds the zeros.
          ".Lquiet%=:\n"
          FM1_HARMONIC_NEXT_PAIR
          "iff (r11 >= r13) goto .Lwrap%=\n"
          FM1_HARMONIC_READ_FIRST("-56", "32")
          "r8 = r10 + r10 (f) #\nr12 = [sp+36]\n"
          "r9 = r11 + r11 (f) #\nr13 = [sp+36]\n"
          "r14 = r8 * r10 (f) #\n[sp+16] = r3\n"
          "r15 = r9 * r11 (f) #\nr3 = [sp+52]\n"
          "r12 = r14 - r12 (f)\n"
          "r4 = r10 * r2 (f)\n"
          "r13 = r15 - r13 (f)\n"
          "r5 = r11 * r2 (f) #\nr2 = [r0+36]\n"
          "r14 = r8 * r12 (f)\n"
          "r15 = r12 * r2 (f)\n"
          "r10 = r14 - r10 (f)\n"
          "r4 = r4 + r15 (f)\n"
          "r15 = r13 * r2 (f) #\nr2 = [r0+40]\n"
          "r14 = r9 * r13 (f)\n"
          "r5 = r5 + r15 (f)\n"
          "r11 = r14 - r11 (f)\n"
          "r14 = r8 * r10 (f)\n"
          "r6 = r10 * r1 (f)\n"
          "r12 = r14 - r12 (f)\n"
          "r7 = r11 * r1 (f) #\nr1 = [r0+-52]\n"
          "r15 = r10 * r2 (f)\n"
          "r14 = r9 * r11 (f)\n"
          "r4 = r4 + r15 (f)\n"
          "r15 = r11 * r2 (f)\n"
          "r13 = r14 - r13 (f)\n"
          "r5 = r5 + r15 (f)\n"
          "goto .Lfourth%=\n"
          ".Lend%=:\n"
          "r10 = r15\n"
          )
          : "+r"(end), "+r"(organ), "+r"(main), "+r"(table), "+r"(phase),
            "+r"(pitch), "+r"(step)
          : "r"(amplitudes)
          : "r5", "r6", "r7", "r8", "r9", "r11", "r12", "r13", "memory", "cc");
    }
#else
    typedef HarmonicSums<ramp> Sums;
    typedef typename Sums::Group Group;
    const int kFrames = Sums::kFrames;
    const float kCycle = kSineLUTSize;
    float phase = phase_;
    float pitch = frequency_;
    for (; size; size -= kFrames) {
      Group t, previous, current, sum, organ;
      float phases[kFrames];
      for (int j = 0; j < kFrames; ++j) {
        // Round each increment and each phase as separate frames would.
        pitch += pitch_step;
        phase += pitch;
        if (__builtin_expect(phase >= kCycle, 0)) phase -= kCycle;
        phases[j] = phase;
        previous.value[j] = 1.0f;
        current.value[j] = ReadCell(phase);
        t.value[j] = 2.0f * current.value[j];
      }
      Sums::template Bank<true>(sum, organ, t, previous, current, c);
      for (int j = 0; j < kFrames; ++j) *aux++ = organ.value[j];
      for (int j = 0; j < kFrames; ++j) {
        // Scale to table cells before wrapping either phase.
        current.value[j] = ReadCell(phases[j] * 13.0f);
        previous.value[j] = ReadCell(phases[j] * 12.0f + 0.25f * kSineLUTSize);
      }
      Group high;
      Sums::template Bank<false>(high, organ, t, previous, current, c);
      for (int j = 0; j < kFrames; ++j) *out++ = sum.value[j] + high.value[j];
    }
#endif
    phase_ = phase;
    frequency_ = pitch;
  }

  static HARMONIC_INLINE float ReadCell(float cell) {
#pragma clang fp reassociate(off)
    MAKE_INTEGRAL_FRACTIONAL(cell);
    const int index = cell_integral & ((1 << kSineLUTBits) - 1);
    const float a = lut_sine[index];
    return a + (SineNextTap(index) - a) * cell_fractional;
  }

  // Oscillator state, in sine table cells. The scale only changes the
  // exponents, so each sum rounds as it does in cycles.
  float phase_;
  float frequency_;

  // Interleave values and increments in one array for HarmonicSums.
  float ramp_[2 * kNumHarmonics];
  // Attenuation gains while moving, exact rounded endpoints while held.
  float target_[kNumHarmonics];
  // The frequency that the current note asks for.
  float pitch_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  const float* table_;
#endif

  DISALLOW_COPY_AND_ASSIGN(HarmonicOscillator);
};

}  // namespace plaits

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#undef FM1_HARMONIC_READ
#undef FM1_HARMONIC_READ_FIRST
#undef FM1_HARMONIC_NEXT_PAIR
#undef FM1_HARMONIC_HELD
#undef FM1_HARMONIC_HELD_EXIT
#undef FM1_HARMONIC_HELD_BOTH
#undef FM1_HARMONIC_RAMP
#undef FM1_HARMONIC_RAMP_BOTH
#undef FM1_HARMONIC_LOOP
#endif
#undef HARMONIC_INLINE

#endif  // PLAITS_DSP_OSCILLATOR_HARMONIC_OSCILLATOR_H_
