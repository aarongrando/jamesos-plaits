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
// A mixture of 7 sawtooth and square waveforms in the style of divide-down
// organs:
//
// [0]     [1]        [2]     [3]        [4]     [5]        [6]
// Saw 8', Square 8', Saw 4', Square 4', Saw 2', Square 2', Saw 1'
//
// Internally, this renders 4 band-limited sawtooths, from 8' to 1' from a
// single phase counter. The square waveforms are obtained by algebraic
// manipulations on the sawtooths, using the identity:
// Square 16' = 2 Sawtooth 16' - Sawtooth 8'

#ifndef PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
#define PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"

namespace plaits {

class StringSynthOscillator {
 public:
  StringSynthOscillator() { }
  ~StringSynthOscillator() { }

  inline void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    frequency_ = 0.001f;
    a_ = b_ = c_ = d_ = 0.0f;
  }

  struct Drawbars {
    float saw[4];
    float top[3];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Notes that start a block with the same gains share their ramps. The
    // key holds the bits of the note gain, or kNoRamp. After the ramp come
    // the four final gains. The steps are only kept for the lower saws, in
    // case Replay needs them. The last four levels are those of a note that
    // has moved down by some octaves.
    static const uint32_t kNoRamp = ~0u;
    mutable uint32_t key = kNoRamp;
    mutable float start[4];
    mutable uint32_t saws;
    mutable float ramp[48 + 4], step[3], shifted[4];
#endif

    __attribute__((always_inline)) inline void Interpolate(
        float index, const float table[][6]) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      key = kNoRamp;
#endif
      MAKE_INTEGRAL_FRACTIONAL(index);
      const float* row = table[index_integral];
      float registration[6];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Both rows lie within reach of the short loads that share packets.
      __asm__("" : "+w"(row));
#pragma clang loop unroll(full)
#endif
      for (int i = 0; i < 6; ++i) {
        float a = row[i];
        float b = row[i + 6];
        registration[i] = a + (b - a) * index_fractional;
      }
      top[0] = registration[4] - registration[3];
      top[1] = registration[2] - registration[1];
      top[2] = registration[0];
      saw[0] = registration[0] + 2.0f * registration[1];
      saw[1] = top[1] + 2.0f * registration[3];
      saw[2] = top[0] + 2.0f * registration[5];
      saw[3] = -registration[5];
    }
  };

  // One note of a chord. The frequency is that of its third octave.
  struct Note {
    float frequency;
    float gain;
    StringSynthOscillator* voice;
    float* out;
  };

  // Mix these notes in order. Return whether all of them have come to rest.
  static __attribute__((noinline)) bool RenderNotes(
      const Note* note, const Note* last, const Drawbars& drawbars,
      size_t size) {
    bool settled = true;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(size == kRampSize, 1)) {
      return RenderRamps(note, last, drawbars);
    }
    for (; note != last; ++note) {
      settled &= note->voice->RenderPlain(
          note->frequency, note->gain, drawbars, note->out, size);
    }
#else
    for (; note != last; ++note) {
      settled &= note->voice->Render(
          note->frequency, note->gain, drawbars, note->out, size);
    }
#endif
    return settled;
  }

#if !defined(FM1_TOOLCHAIN_PI32V2_LLVM) || !FM1_TOOLCHAIN_PI32V2_LLVM
  __attribute__((noinline)) bool Render(
      float frequency, float gain, const Drawbars& drawbars,
      float* __restrict out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    float a = drawbars.saw[0], b = drawbars.saw[1];
    float c = drawbars.saw[2], d = drawbars.saw[3];
    if (__builtin_expect(frequency > 0.5f, 0)) {
      int shift = 0;
      do {
        if (shift == 3) return false;
        frequency *= 0.5f;
        d = drawbars.top[shift++];
        c = b;
        b = a;
        a = 0.0f;
      } while (frequency > 0.5f);
    }
    if (!size) return true;
    const float n = static_cast<float>(static_cast<int>(size));
    const float df = (frequency - frequency_) / n;
    const float da = (a * gain - a_) / n;
    const float db = (b * gain - b_) / n;
    const float dc = (c * gain - c_) / n;
    const float dd = (d * gain - d_) / n;
    if (__builtin_expect(Tiny(a_) | Tiny(b_) | Tiny(c_) | Tiny(d_) |
                         Tiny(da) | Tiny(db) | Tiny(dc) | Tiny(dd), 0)) {
      return RenderQuiet(df, da, db, dc, dd, out, size);
    }
    return RenderImpl<false, true>(df, da, db, dc, dd, out, size);
  }
#endif

  // An empty channel, before the first note.
  static __attribute__((noinline)) void Clear(float* to, size_t n) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    for (; n >= 2 * kRampSize; n -= 2 * kRampSize) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < 2 * kRampSize; ++i) to[i] = 0.0f;
      to += 2 * kRampSize;
    }
    if (n >= kRampSize) {
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kRampSize; ++i) to[i] = 0.0f;
      to += kRampSize;
      n -= kRampSize;
    }
#pragma clang loop unroll(disable)
#endif
    for (; n; --n) *to++ = 0.0f;
  }

  __attribute__((noinline)) void RenderSettled(
      float* out, size_t size, bool first = false) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    uint32_t saws = 0;
    if (__builtin_expect(!(Tiny(a_) | Tiny(b_)) && size, 1)) {
      if (Stuck(d_) && CanDrop()) saws = Stuck(c_) ? 2 : Tiny(c_) ? 0 : 3;
      if (!saws && !(Tiny(c_) | Tiny(d_))) saws = 4;
    }
    if (first) {
      // A channel starts at positive zero. The third and fourth saws
      // have separate centres. With both gains active, at least one
      // product is nonzero, so the sum cannot be negative zero. The
      // saved sample already has the reference sign. An edge subtracts
      // a correction, which also preserves positive zero at cancellation.
      if (saws == 4 && !(size & 3) && c_ != 0.0f && d_ != 0.0f) {
        saws = 5;
      } else {
        Clear(out, size);
      }
    }
    if (__builtin_expect(saws != 0, 1)) {
      RenderHeld(saws, out, size);
      return;
    }
    RenderQuiet(0, 0, 0, 0, 0, out, size);
#else
    if (first) {
      for (size_t i = 0; i < size; ++i) out[i] = 0.0f;
    }
    if (Tiny(a_) | Tiny(b_) | Tiny(c_) | Tiny(d_)) {
      RenderQuiet(0, 0, 0, 0, 0, out, size);
    } else {
      RenderImpl<true, true>(0, 0, 0, 0, 0, out, size);
    }
#endif
  }

 private:
  // Moving blocks of this size share a ramp. Other sizes take a slower loop.
  static const size_t kRampSize = 12;

  __attribute__((noinline)) bool RenderQuiet(
      float df, float da, float db, float dc, float dd,
      float* __restrict out, size_t size) {
    return RenderImpl<false, false>(df, da, db, dc, dd, out, size);
  }

  // A nonzero starting level or increment of at least 2^-46 is
  // a multiple of 2^-69. Even after cancellation, multiplying by
  // a nonzero phase difference (>= 2^-25) and an octave factor
  // (>= 2^-3) is normal, so we can rescale before adding the ramp.
  static inline bool Tiny(float x) {
    uint32_t bits;
    __builtin_memcpy(&bits, &x, sizeof(bits));
    // Strip the sign and exclude both zeros. The exponent bias is 127.
    uint32_t minus_one = ~0u;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep this in a register to shift and subtract in one instruction.
    __asm__("" : "+r"(minus_one));
#endif
    return minus_one + (bits << 1) < ((127u - 46u) << 24) - 1u;
  }

  static inline const float* Centres(int segment) {
    // Within a segment each saw has a fixed centre. The phase minus
    // its centre gives exactly the original two subtractions, since
    // removing the integer part of each saw is exact.
    static constexpr float centres[8][4] = {
      { 2, 1, 0.5f, 1 }, { 2, 1, 1.5f, 2 },
      { 2, 3, 2.5f, 3 }, { 2, 3, 3.5f, 4 },
      { 6, 5, 4.5f, 5 }, { 6, 5, 5.5f, 6 },
      { 6, 7, 6.5f, 7 }, { 6, 7, 7.5f, 8 }
    };
    return centres[segment];
  }

  __attribute__((always_inline)) inline void SaveSample(float next) {
    // The reference starts each sum at +0. The output is accumulated
    // into a cleared channel. Keep the same sign on the saved sample
    // when the last product of a fading oscillator rounds to -0.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    __asm__("%0 = %0 + %1 (f)" : "+r"(next) : "r"(0.0f));
    next_sample_ = next;
#else
    next_sample_ = 0.0f + next;
#endif
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#define PLAITS_STRING_HELD_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_HELD_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_HELD_edge%=\n"
#define PLAITS_STRING_HELD_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[a] (f)\n"
// On the first note, write the existing sample directly. On the second
// one, read the first note and add to it before storing.
#define PLAITS_STRING_HELD_SUM \
  "%[x] = %[phase] - %[x] (f) #\n%[w] = [%[out]+0]\n" \
  "%[z] = %[phase] - %[z] (f)\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[k]+8]\n"
#define PLAITS_STRING_WRITE_SUM \
  "%[x] = %[phase] - %[x] (f) #\n%[w] = [%[k]+8]\n" \
  "%[z] = %[phase] - %[z] (f)\n"
#define PLAITS_STRING_STORE(sum, advance) \
  sum \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[w] = %[phase] - %[w] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[z] = %[z] * %[c] (f)\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[w] = %[w] * %[d] (f)\n" \
  advance \
  "%[y] = %[y] + %[z] (f)\n" \
  "%[now] = %[y] + %[w] (f)\n"
#define PLAITS_STRING_HELD_MIX \
  PLAITS_STRING_STORE(PLAITS_STRING_HELD_SUM, PLAITS_STRING_HELD_NEXT)
#define PLAITS_STRING_HELD_LAST \
  PLAITS_STRING_STORE(PLAITS_STRING_HELD_SUM, "")
#define PLAITS_STRING_WRITE_NEXT PLAITS_STRING_HELD_NEXT
#define PLAITS_STRING_WRITE_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_WRITE_edge%=\n"
#define PLAITS_STRING_WRITE_MOVE PLAITS_STRING_HELD_MOVE
#define PLAITS_STRING_WRITE_MIX \
  PLAITS_STRING_STORE(PLAITS_STRING_WRITE_SUM, PLAITS_STRING_HELD_NEXT)
#define PLAITS_STRING_WRITE_LAST \
  PLAITS_STRING_STORE(PLAITS_STRING_WRITE_SUM, "")
// The byte offset into the jump table is ready well before the jump.
#define PLAITS_STRING_HELD_EDGE \
  "%[y] = %[phase] - %[edge] (f)\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[y] = %[y] / %[f] (f)\n" \
  "%[k] = %[k] + 16\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[z] = %[a] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%} else %{\n" \
  "%[z] = 0\n" \
  "%}\n" \
  "if ((%[x] & 3) == 0) %{\n" \
  "%[w] = %[b] + %[b] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "if ((%[x] & 1) == 0) %{\n" \
  "%[z] = %[z] + %[c] (f)\n" \
  "%}\n" \
  "%[edge] = [%[k]+12]\n" \
  "%[w] = 0x3F000000\n" \
  "%[w] = %[w] * %[d] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[w] = %[end] - %[out]\n" \
  "%[x] = %[y] * %[z] (f)\n" \
  "%[w] = %[w] & 28\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+4]\n" \
  "%[w] = %[w] >> 1\n" \
  "%[y] = %[y] * %[a] (f)\n" \
  "%[y] = %[y] + %[x] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_QUIET_MOVE \
  "%[f] = %[f] + %[x] (f) #\n%[z] = [%[ramp]+8]\n" \
  "%[a] = %[a] + %[y] (f) #\n%[w] = [%[k]+12]\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[y] = [%[ramp]+12]\n" \
  "%[b] = %[b] + %[z] (f) #\n%[x] = [%[ramp]+20]\n" \
  "iff (%[phase] >= %[w]) goto .Lstring_QUIET_edge%=\n" \
  "%[c] = %[c] + %[y] (f) #\n%[z] = [%[ramp]+16]\n" \
  "%[sum] = %[phase] - %[x] (f) #\n%[x] = [%[k]+0]\n" \
  "%[d] = %[d] + %[z] (f) #\n%[y] = [%[k]+4]\n" \
  "%[sum] = %[sum] * %[a] (f) #\n%[w] = [%[ramp]+24]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[z] = [%[k]+8]\n" \
  "%[sum] = %[sum] * %[w] (f)\n"
#define PLAITS_STRING_QUIET_MIX \
  "%[y] = %[phase] - %[y] (f) #\n%[w] = [%[ramp]+28]\n" \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[now] = %[now] + %[now] (f)\n" \
  "%[x] = %[x] * %[w] (f) #\n%[w] = [%[out]+0]\n" \
  "%[y] = %[y] * %[c] (f)\n" \
  "%[z] = %[phase] - %[z] (f)\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[ramp]+32]\n" \
  "%[sum] = %[sum] + %[x] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] * %[w] (f) #\n%[x] = [%[ramp]+0]\n" \
  "%[z] = %[z] * %[d] (f)\n" \
  "%[sum] = %[sum] + %[y] (f) #\n%[y] = [%[ramp]+4]\n" \
  "%[now] = %[sum] + %[z] (f)\n"
#define PLAITS_STRING_QUIET_EDGE \
  "%[c] = %[c] + %[y] (f) #\n%[z] = [%[ramp]+16]\n" \
  "%[sum] = %[phase] - %[w] (f)\n" \
  "%[y] = ftoi(%[w]) (trunc)\n" \
  "%[d] = %[d] + %[z] (f)\n" \
  "%[sum] = %[sum] / %[f] (f)\n" \
  "%[k] = %[k] + 16\n" \
  "if (%[y] == 8) %{\n" \
  "%[phase] = %[phase] - %[w] (f)\n" \
  "%[w] = %[a]\n" \
  "%[k] = %[k] + -128\n" \
  "%} else %{\n" \
  "%[w] = 0\n" \
  "%}\n" \
  "if ((%[y] & 3) == 0) %{\n" \
  "%[w] = %[w] + %[b] (f)\n" \
  "%}\n" \
  "if ((%[y] & 1) == 0) %{\n" \
  "%[w] = %[w] + %[c] (f)\n" \
  "%}\n" \
  "%[z] = 0x3F000000\n" \
  "%[x] = 0x3F800000\n" \
  "%[w] = %[w] + %[d] (f)\n" \
  "%[y] = %[sum] * %[z] (f)\n" \
  "%[x] = %[x] - %[sum] (f)\n" \
  "%[y] = %[y] * %[sum] (f)\n" \
  "%[z] = %[z] * %[x] (f)\n" \
  "%[y] = %[y] * %[w] (f)\n" \
  "%[z] = %[z] * %[x] (f)\n" \
  "%[now] = %[now] - %[y] (f)\n" \
  "%[z] = %[z] * %[w] (f)\n" \
  "%[y] = 0x40800000\n" \
  "%[sum] = %[phase] - %[y] (f) #\n%[x] = [%[k]+0]\n" \
  "%[sum] = %[sum] * %[a] (f) #\n%[w] = [%[ramp]+24]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[y] = [%[k]+4]\n" \
  "%[sum] = %[sum] * %[w] (f)\n" \
  "%[sum] = %[sum] + %[z] (f) #\n%[z] = [%[k]+8]\n"
#define PLAITS_STRING_THREE_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_THREE_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_THREE_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_done%=\n"
#define PLAITS_STRING_THREE_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[a] (f)\n"
#define PLAITS_STRING_THREE_MIX \
  "%[x] = %[phase] - %[x] (f) #\n%[w] = [%[out]+0]\n" \
  "%[z] = %[phase] - %[z] (f)\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[z] = %[z] * %[c] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[phase] = %[phase] + %[f] (f)\n" \
  "%[y] = %[y] + %[x] (f) #\n%[x] = [%[k]+0]\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_THREE_LAST \
  "%[x] = %[phase] - %[x] (f) #\n%[w] = [%[out]+0]\n" \
  "%[z] = %[phase] - %[z] (f)\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[z] = %[z] * %[c] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_THREE_EDGE \
  "if (%[now] == 0) goto .Lstring_done%=\n" \
  "%[y] = %[phase] - %[edge] (f)\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[y] = %[y] / %[f] (f)\n" \
  "%[k] = %[k] + 16\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[z] = %[a] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%} else %{\n" \
  "%[z] = 0\n" \
  "%}\n" \
  "if ((%[x] & 3) == 0) %{\n" \
  "%[w] = %[b] + %[b] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "if ((%[x] & 1) == 0) %{\n" \
  "%[z] = %[z] + %[c] (f)\n" \
  "%}\n" \
  "%[edge] = [%[k]+12]\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[x] = %[y] * %[z] (f)\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[a] (f)\n" \
  "%[y] = %[y] + %[x] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_LOW_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n"
#define PLAITS_STRING_LOW_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_LOW_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_done%=\n"
#define PLAITS_STRING_LOW_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[w] = [%[out]+0]\n" \
  "%[x] = %[phase] - %[z] (f)\n" \
  "%[y] = %[y] * %[a] (f)\n"
#define PLAITS_STRING_LOW_MIX \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n" \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_LOW_LAST \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[b] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_LOW_EDGE \
  "if (%[now] == 0) goto .Lstring_done%=\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[k] = %[k] + 16\n" \
  "if ((%[x] & 3) == 0) goto .Lstring_LOW_blep%=\n" \
  "%[x] = 0\n" \
  ".Lstring_LOW_join%=:\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[w] = [%[out]+0]\n" \
  "%[y] = %[y] * %[a] (f)\n" \
  "%[z] = [%[k]+0]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[x] = %[phase] - %[z] (f)\n"
#define PLAITS_STRING_LOW_BLEP \
  ".Lstring_LOW_blep%=:\n" \
  "%[y] = %[phase] - %[edge] (f)\n" \
  "%[z] = %[b] + %[b] (f)\n" \
  "%[y] = %[y] / %[f] (f)\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[w] = %[a] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[x] = %[y] * %[z] (f)\n" \
  "goto .Lstring_LOW_join%=\n"
#define PLAITS_STRING_GAIN_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_GAIN_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_GAIN_edge%=\n"
#define PLAITS_STRING_GAIN_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n"
#define PLAITS_STRING_GAIN_MIX \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[k]+8]\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[w] = %[phase] - %[w] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[z] = %[z] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[w] = %[w] * %[u] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n" \
  "%[y] = %[y] + %[z] (f)\n" \
  "%[now] = %[y] + %[w] (f)\n"
#define PLAITS_STRING_GAIN_LAST \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[k]+8]\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[w] = %[phase] - %[w] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[z] = %[z] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[w] = %[w] * %[u] (f)\n" \
  "%[y] = %[y] + %[z] (f)\n" \
  "%[now] = %[y] + %[w] (f)\n"
#define PLAITS_STRING_GAIN_EDGE \
  "%[y] = %[phase] - %[edge] (f) #\n%[u] = [%[g]+0]\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[y] = %[y] / %[f] (f) #\n%[w] = [%[g]+4]\n" \
  "%[k] = %[k] + 16\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[z] = %[u] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%} else %{\n" \
  "%[z] = 0\n" \
  "%}\n" \
  "if ((%[x] & 3) == 0) %{\n" \
  "%[w] = %[w] + %[w] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[w] = [%[g]+8]\n" \
  "if ((%[x] & 1) == 0) %{\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[u] = 0x3F000000 #\n%[w] = [%[g]+12]\n" \
  "%[edge] = [%[k]+12]\n" \
  "%[w] = %[w] * %[u] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[x] = %[y] * %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+0]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n" \
  "%[u] = %[end] - %[out]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[u] = %[u] >> 1\n" \
  "%[x] = %[phase] - %[z] (f) #\n%[z] = [%[k]+4]\n"
#define PLAITS_STRING_PAIR_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n"
#define PLAITS_STRING_PAIR_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_PAIR_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_PAIR_zero%=\n"
#define PLAITS_STRING_PAIR_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[z] (f) #\n%[w] = [%[out]+0]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[u] = [%[g]++=4]\n"
#define PLAITS_STRING_PAIR_MIX \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n" \
  "%[x] = %[x] * %[u] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_PAIR_LAST \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_PAIR_EDGE \
  "if (%[now] == 0) goto .Lstring_PAIR_zero%=\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[k] = %[k] + 16\n" \
  "if ((%[x] & 3) == 0) goto .Lstring_PAIR_blep%=\n" \
  "%[x] = 0\n" \
  ".Lstring_PAIR_join%=:\n" \
  "%[u] = [%[g]++=4]\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+0]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n" \
  "%[edge] = [%[k]+12]\n" \
  "%[y] = %[y] + %[x] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[z] (f)\n"
#define PLAITS_STRING_PAIR_BLEP \
  ".Lstring_PAIR_blep%=:\n" \
  "%[y] = %[phase] - %[edge] (f) #\n%[u] = [%[g]+0]\n" \
  "%[y] = %[y] / %[f] (f) #\n%[z] = [%[g]+4]\n" \
  "%[z] = %[z] + %[z] (f)\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[w] = %[u] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[x] = %[y] * %[z] (f)\n" \
  "goto .Lstring_PAIR_join%=\n"
#define PLAITS_STRING_TRIO_NEXT \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_TRIO_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_TRIO_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_TRIO_zero%=\n"
#define PLAITS_STRING_TRIO_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n"
#define PLAITS_STRING_TRIO_MIX \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[phase] = %[phase] + %[f] (f)\n" \
  "%[z] = %[z] * %[u] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] + %[x] (f) #\n%[x] = [%[k]+0]\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_TRIO_LAST \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[z] = %[z] * %[u] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_TRIO_EDGE \
  "if (%[now] == 0) goto .Lstring_TRIO_zero%=\n" \
  "%[y] = %[phase] - %[edge] (f) #\n%[u] = [%[g]+0]\n" \
  "%[x] = ftoi(%[edge]) (trunc)\n" \
  "%[y] = %[y] / %[f] (f) #\n%[w] = [%[g]+4]\n" \
  "%[k] = %[k] + 16\n" \
  "if (%[x] == 8) %{\n" \
  "%[phase] = %[phase] - %[edge] (f)\n" \
  "%[z] = %[u] * %[four] (f)\n" \
  "%[k] = %[k] + -128\n" \
  "%} else %{\n" \
  "%[z] = 0\n" \
  "%}\n" \
  "if ((%[x] & 3) == 0) %{\n" \
  "%[w] = %[w] + %[w] (f)\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[w] = [%[g]+8]\n" \
  "if ((%[x] & 1) == 0) %{\n" \
  "%[z] = %[z] + %[w] (f)\n" \
  "%}\n" \
  "%[edge] = [%[k]+12]\n" \
  "%[w] = 0x3F800000\n" \
  "%[x] = %[y] * %[y] (f)\n" \
  "%[w] = %[w] - %[y] (f)\n" \
  "%[x] = %[x] * %[z] (f)\n" \
  "%[y] = %[w] * %[w] (f)\n" \
  "%[now] = %[now] - %[x] (f)\n" \
  "%[x] = %[y] * %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[y] = %[phase] - %[four] (f) #\n%[z] = [%[k]+0]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[x] = %[phase] - %[z] (f) #\n%[z] = [%[k]+4]\n"
#define PLAITS_STRING_GLIDE_NEXT \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_GLIDE_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_GAIN_edge%=\n"
#define PLAITS_STRING_GLIDE_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n"
#define PLAITS_STRING_GLIDE_MIX \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[k]+8]\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[w] = %[phase] - %[w] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[z] = %[z] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[w] = %[w] * %[u] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n" \
  "%[y] = %[y] + %[z] (f)\n" \
  "%[now] = %[y] + %[w] (f)\n"
#define PLAITS_STRING_GLIDE_LAST \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f) #\n%[w] = [%[k]+8]\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[w] = %[phase] - %[w] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[z] = %[z] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[w] = %[w] * %[u] (f)\n" \
  "%[y] = %[y] + %[z] (f)\n" \
  "%[now] = %[y] + %[w] (f)\n"
#define PLAITS_STRING_GLIDE2_NEXT \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n"
#define PLAITS_STRING_GLIDE2_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_PAIR_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_PAIR_zero%=\n"
#define PLAITS_STRING_GLIDE2_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[z] (f) #\n%[w] = [%[out]+0]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[u] = [%[g]++=4]\n"
#define PLAITS_STRING_GLIDE2_MIX \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[z] = [%[k]+0]\n" \
  "%[x] = %[x] * %[u] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_GLIDE2_LAST \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f)\n" \
  "%[now] = %[y] + %[x] (f) #\n[%[out]++=4] = %[now]\n"
#define PLAITS_STRING_GLIDE3_NEXT \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[phase] = %[phase] + %[f] (f) #\n%[x] = [%[k]+0]\n"
#define PLAITS_STRING_GLIDE3_TEST \
  "iff (%[phase] >= %[edge]) goto .Lstring_TRIO_edge%=\n" \
  "if (%[now] == 0) goto .Lstring_TRIO_zero%=\n"
#define PLAITS_STRING_GLIDE3_MOVE \
  "%[y] = %[phase] - %[four] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[x] = %[phase] - %[x] (f) #\n%[z] = [%[k]+4]\n" \
  "%[y] = %[y] * %[u] (f) #\n%[w] = [%[out]+0]\n"
#define PLAITS_STRING_GLIDE3_MIX \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[f] = %[f] + %[df] (f)\n" \
  "%[phase] = %[phase] + %[f] (f)\n" \
  "%[z] = %[z] * %[u] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] + %[x] (f) #\n%[x] = [%[k]+0]\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_GLIDE3_LAST \
  "%[z] = %[phase] - %[z] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[now] = %[now] + %[w] (f)\n" \
  "%[x] = %[x] * %[u] (f) #\n%[u] = [%[g]++=4]\n" \
  "%[z] = %[z] * %[u] (f) #\n[%[out]++=4] = %[now]\n" \
  "%[y] = %[y] + %[x] (f)\n" \
  "%[now] = %[y] + %[z] (f)\n"
#define PLAITS_STRING_GLIDE_STOP
#define PLAITS_STRING_PAIR_STOP \
  "if (%[now] == 0) goto .Lstring_PAIR_zero%=\n"
#define PLAITS_STRING_GLIDE2_STOP \
  "if (%[now] == 0) goto .Lstring_PAIR_zero%=\n"
#define PLAITS_STRING_TRIO_STOP \
  "if (%[now] == 0) goto .Lstring_TRIO_zero%=\n"
#define PLAITS_STRING_GLIDE3_STOP \
  "if (%[now] == 0) goto .Lstring_TRIO_zero%=\n"
#define PLAITS_STRING_STEP(MODE, LEFT) \
  PLAITS_STRING_##MODE##_TEST \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix" #LEFT "_%=:\n" \
  PLAITS_STRING_##MODE##_MIX
// The last sample before a jump leaves the phase where it is.
#define PLAITS_STRING_FINISH(MODE) \
  PLAITS_STRING_##MODE##_TEST \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix1_%=:\n" \
  PLAITS_STRING_##MODE##_LAST
#define PLAITS_STRING_LOOP4(MODE) \
  ".Lstring_" #MODE "_top%=:\n" \
  PLAITS_STRING_##MODE##_NEXT \
  PLAITS_STRING_STEP(MODE, 4) \
  PLAITS_STRING_STEP(MODE, 3) \
  PLAITS_STRING_STEP(MODE, 2) \
  PLAITS_STRING_FINISH(MODE) \
  "if (%[out] != %[end]) goto .Lstring_" #MODE "_top%=\n" \
  PLAITS_STRING_##MODE##_STOP \
  "goto .Lstring_done%=\n"
#define PLAITS_STRING_LOOP2(MODE) \
  ".Lstring_" #MODE "_top%=:\n" \
  PLAITS_STRING_##MODE##_NEXT \
  PLAITS_STRING_STEP(MODE, 2) \
  PLAITS_STRING_FINISH(MODE) \
  "if (%[out] != %[end]) goto .Lstring_" #MODE "_top%=\n" \
  PLAITS_STRING_##MODE##_STOP \
  "goto .Lstring_done%=\n"
#define PLAITS_STRING_REJOIN2(MODE, LEFT) \
  ".Lstring_" #MODE "_rejoin%=:\n" \
  "%[" LEFT "] = %[end] - %[out]\n" \
  "if ((%[" LEFT "] & 4) != 0) goto .Lstring_" #MODE "_mix1_%=\n" \
  "goto .Lstring_" #MODE "_mix2_%=\n"
#define PLAITS_STRING_REJOIN4(MODE, LEFT) \
  "%[" LEFT "] = %[end] - %[out]\n" \
  "%[" LEFT "] = %[" LEFT "] & 12\n" \
  "if (%[" LEFT "] == 12) goto .Lstring_" #MODE "_mix3_%=\n" \
  "if (%[" LEFT "] == 8) goto .Lstring_" #MODE "_mix2_%=\n" \
  "if (%[" LEFT "] == 4) goto .Lstring_" #MODE "_mix1_%=\n" \
  "goto .Lstring_" #MODE "_mix4_%=\n"
// Return to the mix of the current sample. The first entry is never used.
// The bare semicolon prints the jump the way r3_schedule.py checks it.
#define PLAITS_STRING_REJOIN12(MODE, LEFT, TABLE) \
  "tbh [%[" LEFT "]] ;\n" \
  ".Ljts" #TABLE "%=:\n" \
  ".short (.Lstring_" #MODE "_mix12_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix1_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix2_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix3_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix4_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix5_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix6_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix7_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix8_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix9_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix10_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix11_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix12_%=-.Ljts" #TABLE "%=)/2\n" \
  ".p2align 1, 0x0\n"
#define PLAITS_STRING_BACK8(MODE, LEFT, TABLE) \
  "tbh [%[" LEFT "]] ;\n" \
  ".Ljts" #TABLE "%=:\n" \
  ".short (.Lstring_" #MODE "_mix8_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix1_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix2_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix3_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix4_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix5_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix6_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_mix7_%=-.Ljts" #TABLE "%=)/2\n" \
  ".p2align 1, 0x0\n"
#define PLAITS_STRING_ENTER8(MODE, LEFT, TABLE) \
  "%[" LEFT "] = %[z] & 7\n" \
  "%[" LEFT "] = %[" LEFT "] << 1\n" \
  PLAITS_STRING_##MODE##_NEXT \
  "tbh [%[" LEFT "]] ;\n" \
  ".Ljts" #TABLE "%=:\n" \
  ".short (.Lstring_" #MODE "_run8_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run1_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run2_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run3_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run4_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run5_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run6_%=-.Ljts" #TABLE "%=)/2\n" \
  ".short (.Lstring_" #MODE "_run7_%=-.Ljts" #TABLE "%=)/2\n" \
  ".p2align 1, 0x0\n"
#define PLAITS_STRING_LOOP8(MODE) \
  ".Lstring_" #MODE "_top%=:\n" \
  PLAITS_STRING_##MODE##_NEXT \
  ".Lstring_" #MODE "_run8_%=:\n" PLAITS_STRING_STEP(MODE, 8) \
  ".Lstring_" #MODE "_run7_%=:\n" PLAITS_STRING_STEP(MODE, 7) \
  ".Lstring_" #MODE "_run6_%=:\n" PLAITS_STRING_STEP(MODE, 6) \
  ".Lstring_" #MODE "_run5_%=:\n" PLAITS_STRING_STEP(MODE, 5) \
  ".Lstring_" #MODE "_run4_%=:\n" PLAITS_STRING_STEP(MODE, 4) \
  ".Lstring_" #MODE "_run3_%=:\n" PLAITS_STRING_STEP(MODE, 3) \
  ".Lstring_" #MODE "_run2_%=:\n" PLAITS_STRING_STEP(MODE, 2) \
  ".Lstring_" #MODE "_run1_%=:\n" PLAITS_STRING_FINISH(MODE) \
  "if (%[out] != %[end]) goto .Lstring_" #MODE "_top%=\n"
#define PLAITS_STRING_LOOP12(MODE) \
  ".Lstring_" #MODE "_top%=:\n" \
  PLAITS_STRING_##MODE##_NEXT \
  PLAITS_STRING_STEP(MODE, 12) \
  PLAITS_STRING_STEP(MODE, 11) \
  PLAITS_STRING_STEP(MODE, 10) \
  PLAITS_STRING_STEP(MODE, 9) \
  PLAITS_STRING_STEP(MODE, 8) \
  PLAITS_STRING_STEP(MODE, 7) \
  PLAITS_STRING_STEP(MODE, 6) \
  PLAITS_STRING_STEP(MODE, 5) \
  PLAITS_STRING_STEP(MODE, 4) \
  PLAITS_STRING_STEP(MODE, 3) \
  PLAITS_STRING_STEP(MODE, 2) \
  PLAITS_STRING_FINISH(MODE)
#define PLAITS_STRING_RUN4(MODE, LEFT) \
  "if ((%[z] & 3) != 0) goto .Lstring_" #MODE "_part%=\n" \
  ".Lstring_" #MODE "_top%=:\n" \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix4%=:\n" \
  PLAITS_STRING_##MODE##_MIX \
  ".Lstring_" #MODE "_run3%=:\n" \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix3%=:\n" \
  PLAITS_STRING_##MODE##_MIX \
  ".Lstring_" #MODE "_run2%=:\n" \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix2%=:\n" \
  PLAITS_STRING_##MODE##_MIX \
  ".Lstring_" #MODE "_run1%=:\n" \
  PLAITS_STRING_##MODE##_MOVE \
  ".Lstring_" #MODE "_mix1%=:\n" \
  PLAITS_STRING_##MODE##_MIX \
  "if (%[out] != %[end]) goto .Lstring_" #MODE "_top%=\n" \
  "goto .Lstring_done%=\n" \
  ".Lstring_" #MODE "_part%=:\n" \
  "%[z] = %[z] & 3\n" \
  "if (%[z] == 3) goto .Lstring_" #MODE "_run3%=\n" \
  "if (%[z] == 2) goto .Lstring_" #MODE "_run2%=\n" \
  "goto .Lstring_" #MODE "_run1%=\n" \
  ".Lstring_" #MODE "_edge%=:\n" \
  PLAITS_STRING_##MODE##_EDGE \
  "%[" LEFT "] = %[end] - %[out]\n" \
  "%[" LEFT "] = %[" LEFT "] & 12\n" \
  "if (%[" LEFT "] == 12) goto .Lstring_" #MODE "_mix3%=\n" \
  "if (%[" LEFT "] == 8) goto .Lstring_" #MODE "_mix2%=\n" \
  "if (%[" LEFT "] == 4) goto .Lstring_" #MODE "_mix1%=\n" \
  "goto .Lstring_" #MODE "_mix4%=\n"
#endif

  static inline uint32_t Bits(float x) {
    uint32_t bits;
    __builtin_memcpy(&bits, &x, sizeof(bits));
    return bits;
  }

  // After a fade a gain can stay subnormal for good. The other saws add up
  // to zero or at least 2^-97 of the original level, so a gain below 2^-125
  // only counts when that sum is zero. The loops stop at a zero sum. A
  // positive first gain keeps that zero positive. The saved sample must
  // also be too large for a small step to change.
  static inline bool Stuck(float x) {
    // A zero step can still turn -0 into +0 on the first sample.
    // Keep that addition in the ramp so the stored gain matches too.
    const uint32_t bits = Bits(x);
    return (bits << 1) < (2u << 24) && bits != 0x80000000u;
  }

  inline bool CanDrop() const {
    return a_ > 0.0f && Bits(next_sample_) << 1 >= (127u - 90u) << 24;
  }

  // Repeat the finished samples with all four saws for the exact state,
  // then mix the rest.
  __attribute__((noinline)) bool Repeat(
      float df, float da, float db, float dc,
      float* __restrict out, size_t done, size_t size) {
    size -= done;
    out += done;
    bool fixed = true;
    do {
      float skip = 0.0f;
      fixed &= RenderQuiet(df, da, db, dc, 0, &skip, 1);
    } while (--done);
    return RenderQuiet(df, da, db, dc, 0, out, size) && fixed;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Mix two, three or four saws at a steady pitch and level. The loops need
  // every register, so the loads and the scaling stay in the same piece.
  __attribute__((always_inline)) inline void RenderHeld(
      uint32_t saws, float* __restrict out, size_t size) {
    float phase, current, edge, w, f, a, b, c, d, four;
    float* end;
    float* to = out;
    const float* centre = Centres(0);
    uint32_t x = saws, z = size;
    uintptr_t y = reinterpret_cast<uintptr_t>(this);
    __asm__ volatile(
        "%[w] = [%[y]+12]\n"
        "%[phase] = [%[y]+0]\n"
        "%[four] = 0x3E800000 #\n%[now] = [%[y]+4]\n"
        "%[a] = %[w] * %[four] (f) #\n%[w] = [%[y]+16]\n"
        "%[edge] = ftoi(%[phase]) (trunc)\n"
        "%[four] = 0x3F000000\n"
        "%[now] = %[now] + %[now] (f)\n"
        "%[b] = %[w] * %[four] (f) #\n%[w] = [%[y]+20]\n"
        "%[edge] = %[edge] << 4\n"
        "%[end] = %[z] << 2\n"
        "%[c] = %[w] #\n%[w] = [%[y]+24]\n"
        "%[k] = %[k] + %[edge]\n"
        "%[end] = %[end] + %[out]\n"
        "%[f] = [%[y]+8]\n"
        "%[d] = %[w] + %[w] (f)\n"
        "%[edge] = [%[k]+12]\n"
        "%[four] = 0x40800000\n"
        "if (%[x] == 5) goto .Lstring_WRITE_enter%=\n"
        "if (%[x] == 3) goto .Lstring_THREE%=\n"
        "if (%[x] != 4) goto .Lstring_LOW%=\n"
        "if ((%[z] & 7) == 0) goto .Lstring_HELD_top%=\n"
        PLAITS_STRING_ENTER8(HELD, "z", 9003)
        ".Lstring_HELD_edge%=:\n"
        PLAITS_STRING_HELD_EDGE
        PLAITS_STRING_BACK8(HELD, "w", 9001)
        PLAITS_STRING_LOOP8(HELD)
        // Only the shorter loops stop at a zero sum.
        "%[x] = 1\n"
        "goto .Lstring_quit%=\n"
        ".Lstring_WRITE_enter%=:\n"
        "if ((%[z] & 4) == 0) goto .Lstring_WRITE_top%=\n"
        PLAITS_STRING_WRITE_NEXT
        "goto .Lstring_WRITE_run4_%=\n"
        ".Lstring_WRITE_edge%=:\n"
        PLAITS_STRING_HELD_EDGE
        PLAITS_STRING_BACK8(WRITE, "w", 9012)
        PLAITS_STRING_LOOP8(WRITE)
        "%[x] = 1\n"
        "goto .Lstring_quit%=\n"
        ".Lstring_THREE%=:\n"
        "if ((%[z] & 1) == 0) goto .Lstring_THREE_top%=\n"
        PLAITS_STRING_THREE_NEXT
        "goto .Lstring_THREE_run1%=\n"
        ".Lstring_THREE_edge%=:\n"
        PLAITS_STRING_THREE_EDGE
        PLAITS_STRING_REJOIN2(THREE, "w")
        ".Lstring_THREE_top%=:\n"
        PLAITS_STRING_THREE_NEXT
        PLAITS_STRING_STEP(THREE, 2)
        ".Lstring_THREE_run1%=:\n"
        PLAITS_STRING_FINISH(THREE)
        "if (%[out] != %[end]) goto .Lstring_THREE_top%=\n"
        "goto .Lstring_done%=\n"
        ".Lstring_LOW%=:\n"
        "if ((%[z] & 7) == 0) goto .Lstring_LOW_top%=\n"
        PLAITS_STRING_ENTER8(LOW, "x", 9004)
        PLAITS_STRING_LOW_BLEP
        ".Lstring_LOW_edge%=:\n"
        PLAITS_STRING_LOW_EDGE
        "%[z] = %[end] - %[out]\n"
        "%[z] = %[z] & 28\n"
        "%[z] = %[z] >> 1\n"
        "%[edge] = [%[k]+12]\n"
        PLAITS_STRING_BACK8(LOW, "z", 9005)
        PLAITS_STRING_LOOP8(LOW)
        ".Lstring_done%=:\n"
        "%[x] = %[now]\n"
        ".Lstring_quit%=:\n"
        : [phase] "=&r"(phase), [now] "=&w"(current), [out] "+&w"(to),
          [k] "+&w"(centre), [edge] "=&r"(edge), [z] "+&w"(z),
          [x] "+&w"(x), [y] "+&w"(y), [w] "=&w"(w), [f] "=&r"(f),
          [a] "=&r"(a), [b] "=&r"(b), [c] "=&r"(c), [d] "=&r"(d),
          [four] "=&r"(four), [end] "=&r"(end)
        :
        : "cc", "memory");
    if (__builtin_expect(!x, 0)) {
      Repeat(0, 0, 0, 0, out, to - out, size);
      return;
    }
    phase_ = phase;
    SaveSample(current * 0.5f);
  }

  // Any size, pitch and gains, one ramp for each voice and no rescaling.
  __attribute__((noinline)) bool RenderPlain(
      float frequency, float gain, const Drawbars& drawbars,
      float* __restrict out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    float a = drawbars.saw[0], b = drawbars.saw[1];
    float c = drawbars.saw[2], d = drawbars.saw[3];
    int shift = 0;
    while (frequency > 0.5f) {
      if (shift == 3) return false;
      frequency *= 0.5f;
      d = drawbars.top[shift++];
      c = b;
      b = a;
      a = 0.0f;
    }
    if (!size) return true;
    const float n = static_cast<float>(static_cast<int>(size));
    return RenderQuiet(
        (frequency - frequency_) / n, (a * gain - a_) / n,
        (b * gain - b_) / n, (c * gain - c_) / n, (d * gain - d_) / n,
        out, size);
  }


#define PLAITS_STRING_ADD(TO, STEP, FROM) \
  "%[" TO "] = %[" TO "] + %[" STEP "] (f) #\n[%[z]++=4] = %[" FROM "]\n"
#define PLAITS_STRING_TIMES11(X) X X X X X X X X X X X
// Skip saws that rest: the target is zero, and the level is zero or so small
// that a twelfth of it rounds to zero. Rotating the sign into the last bit
// leaves negative zero out.
#define PLAITS_STRING_REST(X, MOVES) \
  "%[y] = %[" X "] <> 31\n" \
  "%[y] = %[y] ^ 1\n" \
  "%[y] = %[y] + -1\n" \
  "if (%[y] > 12) goto " MOVES "\n"
#define PLAITS_STRING_LOW(X) \
  "%[y] = %[" X "] << 1\n" \
  "%[y] = %[y] + -1\n" \
  "%[rest] = umin(%[rest], %[y])\n"
// With bits 28 and 29 of the exponent set in all of them, every level and
// step is between 2^-31 and 2, or negative. Only these can scale by a sum.
#define PLAITS_STRING_CHECK(MODE) \
  "%[df] = %[df] ^ -1\n" \
  "%[x] = " #MODE "\n" \
  "if ((%[df] & 0x30000000) != 0) goto .Lramp_check" #MODE "%=\n" \
  "%[now] = %[now] + 0xFF000000\n" \
  "%[out] = %[out] - 0x00800000\n"
  // Any size but this one takes RenderPlain. Each note in turn takes the last
  // ramp when its gain and the gains it starts from match, or lays out its
  // own. That puts the gains of each sample in the order the loops read them,
  // at twice their level. Saws that have finished a fade are left out.
  // Dividing by 48, 24 and 6 scales the steps along with the gains. Notes
  // with a level or step too small to scale stop here for RenderPlain. The
  // code needs every register, so it stays in one piece.
  static __attribute__((always_inline)) inline bool RenderRamps(
      const Note* note, const Note* last, const Drawbars& drawbars) {
    static_assert(__builtin_offsetof(StringSynthOscillator, phase_) == 0 &&
                  __builtin_offsetof(StringSynthOscillator, frequency_) == 8 &&
                  __builtin_offsetof(StringSynthOscillator, a_) == 12 &&
                  __builtin_offsetof(StringSynthOscillator, d_) == 24 &&
                  __builtin_offsetof(Note, voice) == 8 &&
                  sizeof(Note) == 16 &&
                  __builtin_offsetof(Drawbars, top) == 16 &&
                  __builtin_offsetof(Drawbars, key) == 28 &&
                  __builtin_offsetof(Drawbars, start) == 32 &&
                  __builtin_offsetof(Drawbars, saws) == 48 &&
                  __builtin_offsetof(Drawbars, ramp) == 52 &&
                  __builtin_offsetof(Drawbars, step) == 260 &&
                  __builtin_offsetof(Drawbars, shifted) == 272 &&
                  kRampSize == 12, "the code below uses this layout");
    bool settled = true;
    do {
      float phase, current, f, df, z, w, edge, four;
      const float* gains = drawbars.saw;
      const float* centre = Centres(0);
      float* to;
      uint32_t left, moved;
      StringSynthOscillator* voice;
      const Note* end = last;
      __asm__ volatile(
        // The voice, the end of the list, the centres, whether anything
        // moves, and the drawbars.
        "%[y] = 0\n"
        "[--sp] = {%[g]}\n"
        "[--sp] = {%[y]}\n"
        "[--sp] = {%[k]}\n"
        "[--sp] = {%[end]}\n"
        "[--sp] = {%[g]}\n"
        "%[k] = %[rest]\n"
        "%[four] = 0x3F000000\n"
        "goto .Lstring_first%=\n"
        // The jump table only reaches forward.
        ".Lstring_GAIN_edge%=:\n"
        PLAITS_STRING_GAIN_EDGE
        "if (%[df] != 0) goto .Lstring_GLIDE_rejoin%=\n"
        PLAITS_STRING_REJOIN12(GAIN, "u", 9002)
        ".Lstring_GLIDE_rejoin%=:\n"
        PLAITS_STRING_REJOIN4(GLIDE, "u")
        // The first note always lays out a ramp.
        ".Lstring_first%=:\n"
        "%[z] = [%[k]+0]\n"
        "%[w] = [%[k]+4]\n"
        "%[f] = %[z] #\n%[u] = [%[k]+8]\n"
        "iff (%[z] > %[four]) goto .Lstring_shift%=\n"
        ".Lstring_miss%=:\n"
        "[--sp] = {%[rest]}\n"
        "[--sp] = {%[u]}\n"
        "%[rest] = %[w] #\n[%[g]+28] = %[w]\n"
        "%[z] = %[g] #\n%[now] = [%[u]+12]\n"
        "%[x] = [%[g]+0]\n"
        ".Lramp_start%=:\n"
        "%[y] = 0x42400000\n"
        "%[phase] = %[x] * %[rest] (f) #\n%[out] = [%[u]+16]\n"
        "%[phase] = %[phase] - %[now] (f) #\n%[x] = [%[z]+4]\n"
        "%[phase] = %[phase] / %[y] (f) #\n%[k] = [%[u]+20]\n"
        "%[y] = 0x41C00000\n"
        "%[edge] = %[x] * %[rest] (f) #\n%[x] = [%[z]+8]\n"
        "%[edge] = %[edge] - %[out] (f) #\n%[w] = [%[u]+24]\n"
        "%[df] = %[now] & %[out] #\n%[u] = [%[z]+12]\n"
        "%[edge] = %[edge] / %[y] (f) #\n[%[g]+32] = %[now]\n"
        "%[df] = %[df] & %[phase] #\n[%[g]+36] = %[out]\n"
        "%[end] = %[u] << 1 #\n[%[g]+40] = %[k]\n"
        "%[df] = %[df] & %[edge] #\n[%[g]+44] = %[w]\n"
        "%[z] = %[g] + 52\n"
        "if (%[end] == 0) goto .Lramp_drop%=\n"
        ".Lramp_four%=:\n"
        "%[y] = 0x41400000\n"
        "%[four] = %[x] * %[rest] (f)\n"
        "%[end] = %[u] * %[rest] (f)\n"
        "%[four] = %[four] - %[k] (f)\n"
        "%[end] = %[end] - %[w] (f)\n"
        "%[four] = %[four] / %[y] (f)\n"
        "%[y] = 0x40C00000\n"
        "%[df] = %[df] & %[k]\n"
        "%[end] = %[end] / %[y] (f)\n"
        "%[df] = %[df] & %[w]\n"
        "%[df] = %[df] & %[four]\n"
        "%[df] = %[df] & %[end]\n"
        PLAITS_STRING_CHECK(4)
        "%[w] = %[w] + 0x00800000\n"
        ".Lramp_ready4%=:\n"
        "%[now] = %[now] + %[phase] (f)\n"
        PLAITS_STRING_TIMES11(
            PLAITS_STRING_ADD("out", "edge", "now") PLAITS_STRING_ADD("k", "four", "out")
            PLAITS_STRING_ADD("w", "end", "k") PLAITS_STRING_ADD("now", "phase", "w"))
        PLAITS_STRING_ADD("out", "edge", "now") PLAITS_STRING_ADD("k", "four", "out")
        PLAITS_STRING_ADD("w", "end", "k")
        "%[y] = 0x3F000000 #\n[%[z]++=4] = %[w]\n"
        "%[w] = %[w] * %[y] (f)\n"
        "%[df] = 4\n"
        // The last gains follow the ramp, and then whether they all rested.
        ".Lramp_last%=:\n"
        "%[y] = 0x40800000\n"
        "%[now] = %[now] * %[y] (f) #\n%[x] = [%[g]+32]\n"
        "%[out] = %[out] + %[out] (f) #\n%[u] = [%[g]+36]\n"
        "%[x] = %[x] ^ %[now] #\n[%[z]+0] = %[now]\n"
        "%[y] = %[u] ^ %[out] #\n%[u] = [%[g]+40]\n"
        "%[y] = %[y] | %[x] #\n%[x] = [%[g]+44]\n"
        "%[u] = %[u] ^ %[k] #\n[%[z]+4] = %[out]\n"
        "%[y] = %[y] | %[u] #\n[%[z]+8] = %[k]\n"
        "%[x] = %[x] ^ %[w] #\n[%[z]+12] = %[w]\n"
        "%[y] = %[y] | %[x] #\n%[x] = [sp+20]\n"
        "if (%[df] != 4) goto .Lramp_few%=\n"
        ".Lramp_moved%=:\n"
        "%[x] = %[x] | %[y]\n"
        "[sp+20] = %[x]\n"
        ".Lramp_end%=:\n"
        "%[x] = %[df]\n"
        "{%[u]} = [sp++]\n"
        "{%[rest]} = [sp++]\n"
        "%[k] = %[rest] #\n[%[g]+48] = %[x]\n"
        "[sp+0] = %[u]\n"
        "%[z] = [%[u]+0]\n"
        "%[w] = [%[u]+8]\n"
        ".Lstring_ready%=:\n"
        "%[y] = %[f] #\n%[out] = [%[k]+12]\n"
        "%[df] = 0 #\n%[k] = [sp+8]\n"
        "%[f] = %[w] #\n%[x] = [%[g]+48]\n"
        "if (%[y] != %[w]) %{\n"
        "%[y] = %[y] - %[w] (f)\n"
        "%[four] = 0x41400000\n"
        "%[df] = %[y] / %[four] (f)\n"
        "%[y] = %[f] + %[df] (f)\n"
        "%}\n"
        "%[phase] = %[z] #\n%[now] = [%[u]+4]\n"
        "%[z] = ftoi(%[z]) (trunc)\n"
        "%[end] = %[out] + 48\n"
        "%[z] = %[z] << 4\n"
        "%[k] = %[k] + %[z]\n"
        "%[now] = %[now] + %[now] (f)\n"
        "%[four] = 0x40800000\n"
        "%[g] = %[g] + 52 #\n%[w] = [%[k]+12]\n"
        "%[edge] = %[w]\n"
        "if (%[x] != 4) goto .Lstring_faded%=\n"
        "if (%[y] != %[f]) goto .Lstring_GLIDE_top%=\n"
        // The step can still be too small to change the pitch.
        "%[df] = 0\n"
        PLAITS_STRING_LOOP12(GAIN)
        // The four gains to save follow the ramp, or the part of it in use.
        ".Lstring_done%=:\n"
        "%[four] = 0x3F000000 #\n%[x] = [sp+0]\n"
        "%[now] = %[now] * %[four] (f) #\n%[u] = [%[g]+0]\n"
        "%[y] = 0 #\n%[z] = [%[g]+4]\n"
        "%[now] = %[now] + %[y] (f) #\n%[w] = [%[g]+8]\n"
        "%[k] = %[rest] #\n[%[x]+12] = %[u]\n"
        "%[z] = %[phase] #\n[%[x]+16] = %[z]\n"
        "%[w] = %[f] #\n[%[x]+20] = %[w]\n"
        "%[k] = %[k] + 16 #\n[%[x]+0] = %[z]\n"
        "%[rest] = %[k] #\n[%[x]+8] = %[w]\n"
        "%[u] = [%[g]+12]\n"
        "%[w] = [sp+4]\n"
        "if (%[df] != 0) %{\n[sp+12] = %[x]\n%}\n"
        "if (%[k] == %[w]) goto .Lstring_last%=\n"
        // The next note. The last two values are saved on the way.
        "%[z] = [%[k]+0]\n"
        "%[g] = [sp+16]\n"
        "%[f] = %[z] #\n[%[x]+4] = %[now]\n"
        "%[w] = [%[k]+4]\n"
        "[%[x]+24] = %[u]\n"
        "%[x] = [%[g]+28]\n"
        "iff (%[z] > %[four]) goto .Lstring_shift%=\n"
        "%[df] = %[w] ^ %[x] #\n%[u] = [%[k]+8]\n"
        "if (%[df] != 0) goto .Lstring_miss%=\n"
        "%[z] = [%[g]+32]\n"
        "%[now] = [%[u]+12]\n"
        "%[x] = [%[u]+16]\n"
        "%[df] = %[now] ^ %[z] #\n%[w] = [%[g]+36]\n"
        "%[now] = [%[u]+20]\n"
        "%[y] = %[x] ^ %[w] #\n%[z] = [%[g]+40]\n"
        "%[df] = %[df] | %[y] #\n%[x] = [%[u]+24]\n"
        "%[y] = %[now] ^ %[z] #\n%[w] = [%[g]+44]\n"
        "%[df] = %[df] | %[y] #\n[sp+0] = %[u]\n"
        "%[y] = %[x] ^ %[w] #\n%[z] = [%[u]+0]\n"
        "%[df] = %[df] | %[y] #\n%[w] = [%[u]+8]\n"
        "if (%[df] == 0) goto .Lstring_ready%=\n"
        // The same gain from another start.
        "%[w] = [%[k]+4]\n"
        "goto .Lstring_miss%=\n"
        PLAITS_STRING_LOOP4(GLIDE)
        // Every gain left out must stay too small to matter.
        ".Lstring_faded%=:\n"
        "if (%[y] == %[f]) %{\n%[df] = 0\n%}\n"
        "if (%[x] == 0) goto .Lstring_plain%=\n"
        "%[y] = 0x25000000 #\n%[z] = [sp+0]\n"
        "%[w] = [%[z]+12]\n"
        "%[z] = [%[z]+4]\n"
        "ifs (%[w] <= 0) goto .Lstring_plain%=\n"
        "%[z] = %[z] << 1\n"
        "if (%[z] < %[y]) goto .Lstring_plain%=\n"
        "if (%[x] == 3) goto .Lstring_three%=\n"
        "if (%[df] != 0) goto .Lstring_GLIDE2_top%=\n"
        PLAITS_STRING_LOOP4(PAIR)
        ".Lstring_PAIR_edge%=:\n"
        PLAITS_STRING_PAIR_EDGE
        "if (%[df] != 0) goto .Lstring_GLIDE2_rejoin%=\n"
        PLAITS_STRING_REJOIN4(PAIR, "z")
        PLAITS_STRING_PAIR_BLEP
        PLAITS_STRING_LOOP2(GLIDE2)
        PLAITS_STRING_REJOIN2(GLIDE2, "z")
        ".Lstring_three%=:\n"
        "if (%[df] != 0) goto .Lstring_GLIDE3_top%=\n"
        PLAITS_STRING_LOOP4(TRIO)
        ".Lstring_TRIO_edge%=:\n"
        PLAITS_STRING_TRIO_EDGE
        "if (%[df] != 0) goto .Lstring_GLIDE3_rejoin%=\n"
        PLAITS_STRING_REJOIN4(TRIO, "u")
        PLAITS_STRING_LOOP2(GLIDE3)
        PLAITS_STRING_REJOIN2(GLIDE3, "u")
        // A first gain that ends at zero could change the sign of a zero sum.
        ".Lramp_few%=:\n"
        "ifs (%[now] > 0) goto .Lramp_moved%=\n"
        ".Lramp_small%=:\n"
        "%[df] = 0\n"
        "goto .Lramp_end%=\n"
        ".Lramp_drop%=:\n"
        PLAITS_STRING_REST("w", ".Lramp_four%=")
        "ifs (%[now] <= 0) goto .Lramp_four%=\n"
        "[%[g]+260] = %[phase]\n"
        "[%[g]+264] = %[edge]\n"
        "%[y] = %[x] << 1\n"
        "if (%[y] != 0) goto .Lramp_three%=\n"
        // Replay reads all three steps at an exact zero crossing. The third
        // saw in a two-saw ramp has a zero step, even after a three-saw note.
        "[%[g]+268] = %[y]\n"
        PLAITS_STRING_REST("k", ".Lramp_three%=")
        PLAITS_STRING_CHECK(2)
        ".Lramp_ready2%=:\n"
        "%[now] = %[now] + %[phase] (f)\n"
        PLAITS_STRING_TIMES11(
            PLAITS_STRING_ADD("out", "edge", "now") PLAITS_STRING_ADD("now", "phase", "out"))
        PLAITS_STRING_ADD("out", "edge", "now")
        "%[df] = 2 #\n[%[z]++=4] = %[out]\n"
        "goto .Lramp_last%=\n"
        ".Lramp_three%=:\n"
        "%[y] = 0x41400000\n"
        "%[four] = %[x] * %[rest] (f)\n"
        "%[four] = %[four] - %[k] (f)\n"
        "%[df] = %[df] & %[k]\n"
        "%[four] = %[four] / %[y] (f)\n"
        "%[df] = %[df] & %[four]\n"
        "[%[g]+268] = %[four]\n"
        PLAITS_STRING_CHECK(3)
        ".Lramp_ready3%=:\n"
        "%[now] = %[now] + %[phase] (f)\n"
        PLAITS_STRING_TIMES11(
            PLAITS_STRING_ADD("out", "edge", "now") PLAITS_STRING_ADD("k", "four", "out")
            PLAITS_STRING_ADD("now", "phase", "k"))
        PLAITS_STRING_ADD("out", "edge", "now") PLAITS_STRING_ADD("k", "four", "out")
        "%[df] = 3 #\n[%[z]++=4] = %[k]\n"
        "goto .Lramp_last%=\n"
        // Zeros can scale too, but only by a product. Look at each value.
        ".Lramp_check4%=:\n"
        "%[rest] = -1\n"
        PLAITS_STRING_LOW("w") PLAITS_STRING_LOW("end")
        "%[w] = %[w] + %[w] (f)\n"
        "goto .Lramp_low3%=\n"
        ".Lramp_check3%=:\n"
        "%[rest] = -1\n"
        ".Lramp_low3%=:\n"
        PLAITS_STRING_LOW("k") PLAITS_STRING_LOW("four")
        "goto .Lramp_low2%=\n"
        ".Lramp_check2%=:\n"
        "%[rest] = -1\n"
        ".Lramp_low2%=:\n"
        PLAITS_STRING_LOW("now") PLAITS_STRING_LOW("out")
        PLAITS_STRING_LOW("phase") PLAITS_STRING_LOW("edge")
        "%[y] = 0x51FFFFFF\n"
        "if (%[rest] < %[y]) goto .Lramp_small%=\n"
        "%[y] = 0x3E800000\n"
        "%[now] = %[now] * %[y] (f)\n"
        "%[y] = 0x3F000000\n"
        "%[out] = %[out] * %[y] (f)\n"
        "if (%[x] == 4) goto .Lramp_ready4%=\n"
        "if (%[x] == 3) goto .Lramp_ready3%=\n"
        "goto .Lramp_ready2%=\n"
        // Move down by octaves. These levels are for this note alone.
        ".Lstring_shift%=:\n"
        "%[z] = %[g] + 16 #\n%[x] = [%[g]+0]\n"
        "%[out] = [%[g]+4]\n"
        ".Lstring_octave%=:\n"
        "%[f] = %[f] * %[four] (f) #\n%[w] = [%[z]++=4]\n"
        "%[now] = %[out]\n"
        "%[out] = %[x]\n"
        "%[x] = 0\n"
        "iff (%[f] <= %[four]) goto .Lstring_lower%=\n"
        "%[y] = %[z] - %[g]\n"
        "if (%[y] != 28) goto .Lstring_octave%=\n"
        "goto .Lstring_plain%=\n"
        ".Lstring_lower%=:\n"
        "%[z] = %[g] + 272\n"
        "[%[z]+0] = %[x]\n"
        "[%[z]+4] = %[out]\n"
        "[%[z]+8] = %[now]\n"
        "[%[z]+12] = %[w]\n"
        "%[y] = %[x] ^ -1 #\n%[w] = [%[k]+4]\n"
        "%[u] = [%[k]+8]\n"
        "%[k] = %[y]\n"
        "[--sp] = {%[rest]}\n"
        "[--sp] = {%[u]}\n"
        "%[rest] = %[w] #\n[%[g]+28] = %[k]\n"
        "%[now] = [%[u]+12]\n"
        "goto .Lramp_start%=\n"
        ".Lstring_PAIR_zero%=:\n"
        "%[u] = 2\n"
        "goto .Lstring_quit%=\n"
        ".Lstring_TRIO_zero%=:\n"
        "%[u] = 3\n"
        "goto .Lstring_quit%=\n"
        ".Lstring_last%=:\n"
        "[%[x]+4] = %[now]\n"
        "[%[x]+24] = %[u]\n"
        "%[u] = 0\n"
        "goto .Lstring_quit%=\n"
        ".Lstring_plain%=:\n"
        "%[u] = 1\n"
        ".Lstring_quit%=:\n"
        "{%[x]} = [sp++]\n"
        "{%[z]} = [sp++]\n"
        "{%[z]} = [sp++]\n"
        "{%[y]} = [sp++]\n"
        "{%[z]} = [sp++]\n"
        : [phase] "=&r"(phase), [now] "=&w"(current), [out] "=&w"(to),
          [k] "+&w"(centre), [g] "+&w"(gains), [edge] "=&r"(edge),
          [f] "=&r"(f), [x] "=&w"(voice), [y] "=&r"(moved), [z] "=&w"(z),
          [w] "=&w"(w), [u] "=&w"(left), [end] "+&r"(end),
          [four] "=&r"(four), [df] "=&r"(df), [rest] "+&r"(note)
        :
        : "cc", "memory");
      settled &= !moved;
      if (__builtin_expect(!left, 1)) break;
      if (left == 1) {
        settled &= note->voice->RenderPlain(
            note->frequency, note->gain, drawbars, note->out, kRampSize);
      } else {
        settled &= Replay(voice, gains, left, to,
                          reinterpret_cast<float*>(
                              reinterpret_cast<uintptr_t>(end)), df);
      }
    } while (++note != last);
    return settled;
  }

#undef PLAITS_STRING_ADD
#undef PLAITS_STRING_TIMES11
#undef PLAITS_STRING_CHECK
#undef PLAITS_STRING_LOW
#undef PLAITS_STRING_REST

  // The ramp holds one gain per saw and sample, so its start follows
  // from the number of samples that were mixed.
  static __attribute__((noinline)) bool Replay(
      StringSynthOscillator* voice, const float* gains, uint32_t saws,
      float* out, float* end, float df) {
    float* const start = end - kRampSize;
    const size_t done = out - start;
    gains -= done * saws;
    const Drawbars* drawbars = reinterpret_cast<const Drawbars*>(
        reinterpret_cast<uintptr_t>(gains) - __builtin_offsetof(Drawbars, ramp));
    // The steps are scaled like the gains in the ramp.
    return voice->Repeat(df, drawbars->step[0] * 4.0f,
                         drawbars->step[1] * 2.0f, drawbars->step[2],
                         start, done, kRampSize);
  }
#endif

  // With scaled set, mix the four saws at twice their level, with each
  // octave factor folded into its gain. Tiny() rules out subnormal
  // products, so every sum is exactly twice the reference and needs no
  // doubling on the way out.
  template<bool settled, bool scaled>
  __attribute__((always_inline)) inline bool RenderImpl(
      float df, float da, float db, float dc, float dd,
      float* __restrict out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    if (!size) return true;
    float phase = phase_, frequency = frequency_;
    float current = scaled ? next_sample_ * 2.0f : next_sample_;
    float a = a_, b = b_, c = c_, d = d_;
    if (scaled) {
      a *= 0.25f;
      b *= 0.5f;
      d *= 2.0f;
      da *= 0.25f;
      db *= 0.5f;
      dd *= 2.0f;
    }
    float ramp[9];
    ramp[0] = df;
    ramp[1] = da;
    ramp[2] = db;
    ramp[3] = dc;
    ramp[4] = dd;
    ramp[5] = 4.0f;
    if (!scaled) {
      ramp[6] = 0.125f;
      ramp[7] = 0.25f;
      ramp[8] = 0.5f;
    }
    const float* centre = Centres(static_cast<int>(phase));
    float* const end = out + size;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Each pass moves the phase, then mixes one sample. An edge corrects
    // both neighbouring samples and rejoins the unrolled loop at its mix, so
    // that the loop always finishes on its last step. The phase moves by less
    // than one and can only enter the next segment. Each load shares a packet
    // with independent arithmetic. Keep the three additions in order.
    static_assert(!settled && !scaled, "the scaled loops are written out");
    uint32_t z = size;
    float w, x = df, y = da, sum;
    __asm__ volatile(
        PLAITS_STRING_RUN4(QUIET, "w")
        ".Lstring_done%=:\n"
        : [phase] "+&r"(phase), [now] "+&w"(current), [out] "+&w"(out),
          [k] "+&w"(centre), [f] "+&r"(frequency), [a] "+&r"(a),
          [b] "+&r"(b), [c] "+&r"(c), [d] "+&r"(d), [x] "+&w"(x),
          [y] "+&w"(y), [z] "+&w"(z), [w] "=&w"(w), [sum] "=&r"(sum)
        : [ramp] "w"(ramp), [end] "r"(end)
        : "cc", "memory");
#else
    do {
      if (!settled) {
        frequency += ramp[0];
        a += ramp[1];
        b += ramp[2];
      }
      phase += frequency;
      if (!settled) {
        c += ramp[3];
        d += ramp[4];
      }
      float blep = 0.0f;
      if (phase >= centre[3]) {
        // The phase moves by less than one, so it enters the next segment.
        // A zero step needs no test. It can only change the sign of a zero,
        // which neither the output nor the saved sample keeps.
        const float edge = centre[3];
        const int segment = static_cast<int>(edge);
        const float t = (phase - edge) / frequency;
        float height = 0.0f;
        centre += 4;
        if (segment == 8) {
          phase -= 8.0f;
          height = scaled ? 8.0f * a : a;
          centre -= 32;
        }
        if (!(segment & 3)) height += scaled ? 4.0f * b : b;
        if (!(segment & 1)) height += scaled ? 2.0f * c : c;
        height += d;
        current -= stmlib::ThisBlepSample(t) * height;
        blep = stmlib::NextBlepSample(t) * height;
      }
      *out++ += scaled ? current : current * 2.0f;
      current = scaled ? (phase - 4.0f) * a : (phase - 4.0f) * a * 0.125f;
      current -= blep;
      current += scaled ? (phase - centre[0]) * b
                        : (phase - centre[0]) * b * 0.25f;
      current += scaled ? (phase - centre[1]) * c
                        : (phase - centre[1]) * c * 0.5f;
      current += (phase - centre[2]) * d;
    } while (out != end);
#endif
    SaveSample(scaled ? current * 0.5f : current);
    phase_ = phase;
    if (settled) return true;
    if (scaled) {
      a *= 4.0f;
      b *= 2.0f;
      d *= 0.5f;
    }
    const bool fixed = frequency == frequency_ &&
        a == a_ && b == b_ && c == c_ && d == d_;
    frequency_ = frequency;
    a_ = a;
    b_ = b;
    c_ = c;
    d_ = d;
    return fixed;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#undef PLAITS_STRING_ENTER8
#undef PLAITS_STRING_GAIN_LAST
#undef PLAITS_STRING_GAIN_NEXT
#undef PLAITS_STRING_GAIN_TEST
#undef PLAITS_STRING_GLIDE_LAST
#undef PLAITS_STRING_GLIDE_NEXT
#undef PLAITS_STRING_GLIDE_TEST
#undef PLAITS_STRING_GLIDE2_LAST
#undef PLAITS_STRING_GLIDE2_NEXT
#undef PLAITS_STRING_GLIDE2_TEST
#undef PLAITS_STRING_GLIDE3_LAST
#undef PLAITS_STRING_GLIDE3_NEXT
#undef PLAITS_STRING_GLIDE3_TEST
#undef PLAITS_STRING_HELD_LAST
#undef PLAITS_STRING_HELD_NEXT
#undef PLAITS_STRING_HELD_TEST
#undef PLAITS_STRING_LOW_LAST
#undef PLAITS_STRING_LOW_NEXT
#undef PLAITS_STRING_LOW_TEST
#undef PLAITS_STRING_PAIR_LAST
#undef PLAITS_STRING_PAIR_NEXT
#undef PLAITS_STRING_PAIR_TEST
#undef PLAITS_STRING_THREE_LAST
#undef PLAITS_STRING_THREE_NEXT
#undef PLAITS_STRING_THREE_TEST
#undef PLAITS_STRING_TRIO_LAST
#undef PLAITS_STRING_TRIO_NEXT
#undef PLAITS_STRING_TRIO_TEST
#undef PLAITS_STRING_GLIDE_STOP
#undef PLAITS_STRING_GLIDE2_STOP
#undef PLAITS_STRING_GLIDE3_STOP
#undef PLAITS_STRING_PAIR_STOP
#undef PLAITS_STRING_TRIO_STOP
#undef PLAITS_STRING_FINISH
#undef PLAITS_STRING_GAIN_EDGE
#undef PLAITS_STRING_GAIN_MIX
#undef PLAITS_STRING_GAIN_MOVE
#undef PLAITS_STRING_GLIDE2_MIX
#undef PLAITS_STRING_GLIDE2_MOVE
#undef PLAITS_STRING_GLIDE3_MIX
#undef PLAITS_STRING_GLIDE3_MOVE
#undef PLAITS_STRING_GLIDE_MIX
#undef PLAITS_STRING_GLIDE_MOVE
#undef PLAITS_STRING_HELD_EDGE
#undef PLAITS_STRING_HELD_SUM
#undef PLAITS_STRING_WRITE_SUM
#undef PLAITS_STRING_STORE
#undef PLAITS_STRING_WRITE_NEXT
#undef PLAITS_STRING_WRITE_MOVE
#undef PLAITS_STRING_WRITE_TEST
#undef PLAITS_STRING_WRITE_MIX
#undef PLAITS_STRING_WRITE_LAST
#undef PLAITS_STRING_HELD_MIX
#undef PLAITS_STRING_HELD_MOVE
#undef PLAITS_STRING_LOOP12
#undef PLAITS_STRING_LOOP2
#undef PLAITS_STRING_LOOP4
#undef PLAITS_STRING_LOOP8
#undef PLAITS_STRING_LOW_BLEP
#undef PLAITS_STRING_LOW_EDGE
#undef PLAITS_STRING_LOW_MIX
#undef PLAITS_STRING_LOW_MOVE
#undef PLAITS_STRING_PAIR_BLEP
#undef PLAITS_STRING_PAIR_EDGE
#undef PLAITS_STRING_PAIR_MIX
#undef PLAITS_STRING_PAIR_MOVE
#undef PLAITS_STRING_QUIET_EDGE
#undef PLAITS_STRING_QUIET_MIX
#undef PLAITS_STRING_QUIET_MOVE
#undef PLAITS_STRING_REJOIN12
#undef PLAITS_STRING_REJOIN2
#undef PLAITS_STRING_REJOIN4
#undef PLAITS_STRING_BACK8
#undef PLAITS_STRING_RUN4
#undef PLAITS_STRING_STEP
#undef PLAITS_STRING_THREE_EDGE
#undef PLAITS_STRING_THREE_MIX
#undef PLAITS_STRING_THREE_MOVE
#undef PLAITS_STRING_TRIO_EDGE
#undef PLAITS_STRING_TRIO_MIX
#undef PLAITS_STRING_TRIO_MOVE
#endif

  float phase_, next_sample_, frequency_;
  float a_, b_, c_, d_;

  DISALLOW_COPY_AND_ASSIGN(StringSynthOscillator);
};

}  // namespace plaits

#endif  // PLAITS_DSP_OSCILLATOR_STRING_SYNTH_OSCILLATOR_H_
