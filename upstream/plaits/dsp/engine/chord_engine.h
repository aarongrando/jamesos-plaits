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
// Chords: wavetable and divide-down organ/string machine.

#ifndef PLAITS_DSP_ENGINE_CHORD_ENGINE_H_
#define PLAITS_DSP_ENGINE_CHORD_ENGINE_H_

#include "plaits/dsp/chords/chord_bank.h"
#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/oscillator/string_synth_oscillator.h"
#include "plaits/dsp/oscillator/wavetable_oscillator.h"

namespace plaits {

const int kChordNumHarmonics = 3;

// Local copy of WavetableOscillator<128, 15>::RenderChord with the same
// arithmetic, but the differentiator/low-pass state and the parameter ramps are
// held in locals for the whole block (the shared class reloads and stores
// differentiator_ through the object every sample).
class ChordWavetableVoice {
 private:
  static const size_t kTableSize = 128;
  static const size_t kNumWaves = 15;
  static const size_t kFirstWaveFrames = 4;

 public:
  // The five notes normally interpolate the same two waves. Cache the
  // integer samples and differences in their exact float representation.
  struct Cell {
    float a, da, b, db;
  };

  struct Cache {
    int index;
    Cell cells[kTableSize];

    __attribute__((noinline)) void Fill(
        int i, const int16_t* const* wavetable) {
      index = i;
      const int16_t* a = wavetable[i];
      const int16_t* b = wavetable[i + 1];
      float left = a[0], right = b[0];
      size_t n = 0;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // The running pair becomes the next cell's start. Integer samples
      // and differences up to 65535 have exact binary32 representations.
      // Each step consumes a signed value from the left wave and reads
      // one ahead. Six steps return all five registers to their roles.
      static_assert(kTableSize == 128 && sizeof(Cell) == 16, "R3 cell layout");
      int32_t x = a[1], y, z;
      Cell* dest = cells;
      const int16_t* l = a + 2;
      const int16_t* r = b + 1;
      size_t runs = kTableSize / 6;
#define PLAITS_CACHE_STEP(a, b, x, y, z) \
          x " = itof(" x ") #\n" y " = h[%6++=2] (u)\n" \
          a " = " x " - " a " (f) #\n[%7++=4] = " a "\n" \
          y " = " y ".l (s) #\n[%7++=4] = " a "\n" \
          y " = itof(" y ") #\n" z " = h[%5++=2] (u)\n" \
          b " = " y " - " b " (f) #\n[%7++=4] = " b "\n" \
          z " = " z ".l (s) #\n[%7++=4] = " b "\n"
      __asm__ volatile(
          "1:\n"
          PLAITS_CACHE_STEP("%0", "%1", "%2", "%3", "%4")
          PLAITS_CACHE_STEP("%2", "%3", "%4", "%1", "%0")
          PLAITS_CACHE_STEP("%4", "%1", "%0", "%3", "%2")
          PLAITS_CACHE_STEP("%0", "%3", "%2", "%1", "%4")
          PLAITS_CACHE_STEP("%2", "%1", "%4", "%3", "%0")
          PLAITS_CACHE_STEP("%4", "%3", "%0", "%1", "%2")
          "if (--%8 != 0) goto 1b\n"
          : "+&w"(left), "+&w"(right), "+&w"(x), "=&w"(y), "=&w"(z),
            "+&w"(l), "+&w"(r), "+&w"(dest), "+&r"(runs)
          : : "cc", "memory");
#undef PLAITS_CACHE_STEP
      n = kTableSize / 6 * 6;
#endif
      for (; n < kTableSize; ++n) {
        const float next_left = a[n + 1];
        const float next_right = b[n + 1];
        cells[n].a = left;
        cells[n].da = next_left - left;
        cells[n].b = right;
        cells[n].db = next_right - right;
        left = next_left;
        right = next_right;
      }
    }
    // The first of two caches takes the even waves and the second one the
    // odd ones, so that a moving wave can cross into its neighbor.
    inline const Cell* Read(int i, const int16_t* const* wavetable) {
      Cache* cache = this + (i & 1);
      if (__builtin_expect(i != cache->index, 0)) cache->Fill(i, wavetable);
      return cache->cells;
    }
  };

  // What the voices of one block share, and room for the rest of a loop.
  struct Waves {
    float f0_step;
    float amp_step;
    float wave_step;
    float one;
    float period;
    float highest;
    uint32_t changed;  // Set once a ramp still moves.
    float frames;
    float amp;
    float wave;
    float lowest;
    float gain_scale;
    const float* ratio;
    // The gain of a note follows ten places after its ratio.
    uint32_t mask;  // One bit per note that goes to aux, and a last one.
    // Where the voice started this block.
    float from_f0;
    float from_amp;
    float note;
    float detune;
    ChordWavetableVoice* voice;
    float target;
    uint32_t from_wave;  // The bits of the last smooth wave, or of none.
    Cache* cache;
    size_t size;
    float* out;
    float* aux;
    float end_wave;
    // The two waves of each frame and how far it lies between them. No
    // waves mark the end.
    struct Blend {
      const Cell* cells;
      float fraction;
    } blend[kBlockSize + 1];

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // All frames between the same two waves.
    __attribute__((always_inline)) inline void Prepare(
        float from, float step, float low, const Cell* cells, size_t groups) {
      Blend* to = blend;
      float x;
#define PLAITS_WAVE_BLEND(next) \
          "%0 = %0 + %4 (f)" next \
          "%1 = %0 - %5 (f) #\n[%2++=4] = %6\n"
#define PLAITS_WAVE_STORE " #\n[%2++=4] = %1\n"
      __asm__ volatile(
          ".Lwave_blend%=:\n"
          PLAITS_WAVE_BLEND("\n")
          PLAITS_WAVE_BLEND(PLAITS_WAVE_STORE)
          PLAITS_WAVE_BLEND(PLAITS_WAVE_STORE)
          PLAITS_WAVE_BLEND(PLAITS_WAVE_STORE)
          "%3 = %3 + -1 #\n[%2++=4] = %1\n"
          "if (%3 != 0) goto .Lwave_blend%=\n"
          : "+&r"(from), "=&w"(x), "+&w"(to), "+&r"(groups)
          : "r"(step), "r"(low), "w"(cells) : "cc", "memory");
#undef PLAITS_WAVE_STORE
#undef PLAITS_WAVE_BLEND
      to->cells = nullptr;
      end_wave = from;
    }

    // Frames on both sides of one or two wave boundaries.
    __attribute__((noinline)) void PrepareCrossing(
        float from, const int16_t* const* wavetable) {
#pragma clang fp reassociate(off)
      const float step = wave_step;
      Blend* to = blend;
      size_t n = size;
#pragma clang loop unroll(disable)
      do {
        from += step;
        const float w = from;
        MAKE_INTEGRAL_FRACTIONAL(w);
        to->cells = cache->Read(w_integral, wavetable);
        to->fraction = w_fractional;
        ++to;
      } while (--n);
      to->cells = nullptr;
      end_wave = from;
    }
#endif

    __attribute__((always_inline)) inline void Init(
        float f0, float waveform, size_t n, Cache* c, float* o, float* a) {
      one = 1.0f;
      period = float(kTableSize);
      frames = static_cast<float>(n);
      lowest = 0.0000001f;
      highest = kMaxFrequency;
      changed = 0;
      gain_scale = 131072.0f;
      note = f0;
      detune = 1.004f;
      target = waveform * float(kNumWaves - 1.0001f);
      from_wave = ~0u;
      cache = c;
      size = n;
      out = o;
      aux = a;
    }
  };

  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    amplitude_ = 0.0f;
    waveform_ = 0.0f;
    lp_ = 0.0f;
    diff_lp_ = 0.0f;
    diff_previous_ = 0.0f;
  }

  // The engine only comes here with at least one whole block.
  void RenderSettled(
      const int16_t* const* wavetable, Cache* cache,
      float* __restrict out, size_t size) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(cache != nullptr, 1)) {
      if (waveform_ == 0.0f) {
        if (__builtin_expect(!(size % kFirstWaveFrames), 1)) {
          RenderFirstWave(cache->Read(0, wavetable), out, size);
          return;
        }
      } else if (__builtin_expect(!(size & 1), 1)) {
        RenderHeldWaves(cache->Read(static_cast<int>(waveform_), wavetable),
                        out, size);
        return;
      }
    }
#endif
    RenderRamps(0.0f, 0.0f, 0.0f, wavetable, out, size);
  }

  bool first_wave() const { return waveform_ == 0.0f; }

  // The next notes of a chord.
  // True when all ramps rest, so that RenderSettled gives the same result
  // for the same targets. A longer call takes smaller steps and rests as
  // well. A shorter one may still move.
  static __attribute__((always_inline)) inline bool RenderChord(
      Waves* waves, const int16_t* const* wavetable) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Notes that start at the same wave share the frames and follow each other
    // without coming back here.
    uint32_t next = 0;
    // The first pass only starts the notes. Hide that, to have one copy.
    __asm__("" : "+r"(next));
#pragma clang loop unroll(disable)
    do {
      uint32_t ready = 0;
      if (next) {
#else
    do {
      waves->voice->PrepareSteps(waves);
#endif
      ChordWavetableVoice* voice = waves->voice;
      const float wave = voice->waveform_;
      const size_t size = waves->size;
      const float wave_step = (waves->target - wave) / waves->frames;
      waves->from_wave = ~0u;  // This step no longer fits that wave.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Between two interior points in the same table cell only the
      // fraction changes. At wave indices below 15, the accumulated
      // rounding error in 12 steps stays below 0.0001. Convert every index
      // near an endpoint. A resting wave can lie anywhere. Less than one
      // whole step touches at most two cells.
      const float move = waves->target - wave;
      if (__builtin_expect(waves->cache && size && !(size & 3) &&
                           size <= kBlockSize, 1) &&
          move < 0.999f && move > -0.999f) {
        ready = 1;
        waves->wave_step = wave_step;
        __builtin_memcpy(&waves->from_wave, &voice->waveform_, sizeof(float));
        const int index = static_cast<int>(wave);
        const float low = float(index);
        const float distance = waves->target - low;
        if (wave_step == 0.0f ||
            (distance >= 0.0001f && distance <= 0.9999f)) {
          waves->Prepare(wave, wave_step, low,
                         waves->cache->Read(index, wavetable), size >> 2);
        } else {
          waves->PrepareCrossing(wave, wavetable);
        }
        if (wave != waves->end_wave) waves->changed = 1;
      } else
#endif
      {
        voice->RenderRamps(
            waves->f0_step, waves->amp_step, wave_step, wavetable,
            waves->mask & 1 ? waves->aux : waves->out, size);
        // A constant increment moves monotonically until it stops rounding
        // to a new value.
        if (waves->from_amp != voice->amplitude_ ||
            waves->from_f0 != voice->frequency_ || wave != voice->waveform_) {
          waves->changed = 1;
        }
        waves->voice = voice + 1;
        waves->mask >>= 1;
      }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        if (waves->mask == 1) break;
      }
      next = RenderMovingWaves(waves, ready);
    } while (next);
#else
    } while (waves->mask != 1);
#endif
    return !waves->changed;
  }

 private:
  // The steps of pitch and gain toward the next note of the chord.
  __attribute__((always_inline)) inline void PrepareSteps(Waves* waves) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    const float gain = waves->ratio[2 * 5];
    float frequency = *waves->ratio++ * waves->note;
    frequency = FiniteClamp(
        frequency * waves->detune, waves->lowest, waves->highest);
    float amplitude = gain * (waves->one - 2.0f * frequency);
    amplitude *= waves->one / (frequency * waves->gain_scale);
    // Phase and frequency are in table samples. Scaling by 128 is exact
    // and removes two multiplications from each iteration.
    waves->from_f0 = frequency_;
    waves->from_amp = waves->amp = amplitude_;
    waves->f0_step = (frequency * waves->period - frequency_) / waves->frames;
    waves->amp_step = (amplitude - amplitude_) / waves->frames;
  }

  static inline float InterpolateWave(
      const int16_t* table, int i, float f) {
    // A signed 16-bit pair and their difference fit exactly in a float.
    // Subtract before conversion to shorten the FP dependency chain.
    table += i;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Only unsigned loads through low registers share packets with the
    // arithmetic, which is worth extending the sign separately.
    __asm__("" : "+w"(table));
    uint32_t low = uint16_t(table[0]);
    uint32_t high = uint16_t(table[1]);
    __asm__("" : "+w"(low), "+w"(high));
    const int32_t a = int16_t(low);
    const int32_t b = int16_t(high);
#else
    const int32_t a = table[0];
    const int32_t b = table[1];
#endif
    return float(a) + float(b - a) * f;
  }

  // Every combination of ramps, wave crossings and sizes. Whole blocks only
  // come here after a jump by a whole wave, so keep it small.
#if defined(__clang__)
  __attribute__((minsize))
#endif
  __attribute__((noinline)) void RenderRamps(
      float f0_step, float amp_step, float wave_step,
      const int16_t* const* wavetable, float* __restrict out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
    float f0 = frequency_;
    float amp = amplitude_;
    float wave = waveform_;
    float lp = lp_;
    float phase = phase_;
    float d_lp = diff_lp_;
    float d_prev = diff_previous_;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
#pragma clang loop unroll(disable)
#endif
    for (; size; --size) {
      f0 += f0_step;
      const float cutoff = FiniteMin(f0, 1.0f);

      phase += f0;
      if (__builtin_expect(phase >= float(kTableSize), 0)) {
        phase -= float(kTableSize);
      }

      const float p = phase;
      MAKE_INTEGRAL_FRACTIONAL(p);
      wave += wave_step;
      const float w = wave;
      MAKE_INTEGRAL_FRACTIONAL(w);
      const float x0 = InterpolateWave(
          wavetable[w_integral], p_integral, p_fractional);
      const float x1 = InterpolateWave(
          wavetable[w_integral + 1], p_integral, p_fractional);
      const float sample = x0 + (x1 - x0) * w_fractional;

      // Differentiate first. At low pitches the two table samples can
      // be much larger than the filter state, and the gain scales as 1/f.
      d_lp += cutoff * ((sample - d_prev) - d_lp);
      d_prev = sample;
      lp += cutoff * (d_lp - lp);
      amp += amp_step;
      *out++ += amp * lp;
    }
    frequency_ = f0;
    amplitude_ = amp;
    waveform_ = wave;
    lp_ = lp;
    phase_ = phase;
    diff_lp_ = d_lp;
    diff_previous_ = d_prev;
  }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Process four moving frames in two pairs per iteration. Every load
  // and store shares a packet with unrelated arithmetic, at least one packet
  // before its result is used. The new and the previous sample swap
  // registers from one frame to the next.

  // The waves on both sides of a moving fraction. At a resting pitch the
  // phase advances early for the next frame, so the last frame of a group
  // saves it first. A frame without waves ends the block.
  //
  // The next note follows as PrepareSteps would start it, as long as the
  // frames fit its wave. Return 1 before one that needs frames of its own, and
  // then resume with those ready. Return 0 after the last note.
  static __attribute__((always_inline)) inline uint32_t RenderMovingWaves(
      Waves* waves, uint32_t ready) {
    float f0, lp, d_lp, d_prev;
    // The voice, then the frames.
    ChordWavetableVoice* v;
    float* out;
    // Short loads reach all fields from here.
    float* center = &waves->note;
    static_assert(sizeof(ChordWavetableVoice) == 28 &&
                  offsetof(Waves, highest) == 20 &&
                  offsetof(Waves, changed) == 24 &&
                  offsetof(Waves, frames) == 28 && offsetof(Waves, amp) == 32 &&
                  offsetof(Waves, wave) == 36 &&
                  offsetof(Waves, lowest) == 40 &&
                  offsetof(Waves, gain_scale) == 44 &&
                  offsetof(Waves, ratio) == 48 && offsetof(Waves, mask) == 52 &&
                  offsetof(Waves, from_f0) == 56 &&
                  offsetof(Waves, from_amp) == 60 &&
                  offsetof(Waves, note) == 64 && offsetof(Waves, detune) == 68 &&
                  offsetof(Waves, voice) == 72 &&
                  offsetof(Waves, from_wave) == 80 &&
                  offsetof(Waves, out) == 92 && offsetof(Waves, aux) == 96 &&
                  offsetof(Waves, end_wave) == 100 &&
                  offsetof(Waves, blend) == 104,
                  "R3 wave layout");
    float q, r, s, u, phase, t, cutoff, period;
#define PLAITS_WAVE_NEXT(next) \
        "%6 = %6 + %7 (f) #\n%4 = [%2+8]\n" \
        "%3 = %3 * " next " (f) #\n%0 = [%2+4]\n"
#define PLAITS_WAVE_SAVE(next) \
        "%0 = %6 #\n%4 = [%2+8]\n" \
        "%3 = %3 * " next " (f) #\n[%14+-28] = %0\n" \
        "%6 = %6 + %7 (f) #\n%0 = [%2+4]\n"
// Each frame looks up the cell of the next one while its filters run, so that
// no load waits for its address.
#define PLAITS_WAVE_LOOK(n, first, second, third) \
        "iff (%6 >= %15) goto .Lwave_wrap" n "%=\n" \
        ".Lwave_phase" n "%=:\n" \
        first \
        "%0 = ftoi(%6) (trunc) #\n%2 = [%5++=4]\n" \
        second \
        "%0 = %0 << 4\n" \
        third \
        "%2 = %2 + %0\n"
#define PLAITS_WAVE_READ(prev, next, store, advance) \
        next " = ftof(%6) (trunc)" store \
        next " = %6 - " next " (f) #\n%3 = [%2+12]\n" \
        advance(next) \
        "%4 = %4 + %3 (f) #\n%2 = [%2+0]\n" \
        "%0 = %0 * " next " (f) #\n%3 = [%14+-60]\n" \
        "%0 = %2 + %0 (f) #\n%2 = [%14+-32]\n" \
        "%4 = %4 - %0 (f) #\n%1 = [%5++=4]\n" \
        "%3 = %2 + %3 (f)\n" \
        "%4 = %4 * %1 (f)\n" \
        next " = %0 + %4 (f) #\n[%14+-32] = %3\n"
#define PLAITS_WAVE_A(prev, next) prev " = " next " - " prev " (f)\n"
#define PLAITS_WAVE_B(prev, next) prev " = " prev " - %9 (f)\n"
#define PLAITS_WAVE_C(prev, next) prev " = " prev " * %12 (f)\n"
#define PLAITS_WAVE_FILTER(prev, next) \
        "%9 = %9 + " prev " (f)\n" \
        prev " = %9 - %8 (f) #\n%4 = [%13+0]\n" \
        prev " = " prev " * %12 (f)\n" \
        "%8 = %8 + " prev " (f)\n" \
        "%3 = %3 * %8 (f)\n" \
        "%4 = %4 + %3 (f)\n"
#define PLAITS_WAVE_REST(n, prev, next) \
        PLAITS_WAVE_LOOK(n, PLAITS_WAVE_A(prev, next), \
                         PLAITS_WAVE_B(prev, next), PLAITS_WAVE_C(prev, next)) \
        PLAITS_WAVE_FILTER(prev, next)
#define PLAITS_WAVE_FRAME(n, prev, next, store) \
        PLAITS_WAVE_READ(prev, next, store, PLAITS_WAVE_NEXT) \
        PLAITS_WAVE_REST(n, prev, next)
#define PLAITS_WAVE_GLIDE(n, prev, next, store, peek) \
        "%7 = %7 + %3 (f)" store \
        "%6 = %6 + %7 (f) #\n%2 = [%5++=4]\n" \
        "iff (%6 >= %15) goto .Lwave_wrap" n "%=\n" \
        ".Lwave_phase" n "%=:\n" \
        "%0 = ftoi(%6) (trunc)\n" \
        "%0 = %0 << 4 #\n%1 = [%5++=4]\n" \
        "%2 = %2 + %0\n" \
        next " = ftof(%6) (trunc) #\n%0 = [%14+-52]\n" \
        next " = %6 - " next " (f) #\n%3 = [%2+12]\n" \
        "%12 = fmin(%7, %0) #\n%4 = [%2+8]\n" \
        "%3 = %3 * " next " (f) #\n%0 = [%2+4]\n" \
        PLAITS_WAVE_MIX(prev, next, " #\n%3 = [%14+-64]\n", peek)
#define PLAITS_WAVE_MIX(prev, next, step, peek) \
        "%4 = %4 + %3 (f) #\n%2 = [%2+0]\n" \
        "%0 = %0 * " next " (f) #\n%3 = [%14+-60]\n" \
        "%0 = %2 + %0 (f) #\n%2 = [%14+-32]\n" \
        "%4 = %4 - %0 (f)\n" \
        "%2 = %2 + %3 (f)\n" \
        "%4 = %4 * %1 (f)\n" \
        next " = %0 + %4 (f) #\n[%14+-32] = %2\n" \
        prev " = " next " - " prev " (f)\n" \
        prev " = " prev " - %9 (f)\n" \
        prev " = " prev " * %12 (f)\n" \
        "%9 = %9 + " prev " (f)\n" \
        prev " = %9 - %8 (f) #\n%4 = [%13+0]\n" \
        prev " = " prev " * %12 (f)" step \
        "%8 = %8 + " prev " (f)\n" \
        "%2 = %2 * %8 (f)" peek \
        "%4 = %4 + %2 (f)\n"
#define PLAITS_WAVE_STORE " #\n[%13++=4] = %4\n"
    __asm__ volatile(
        "%5 = [%14+8]\n"
        "%2 = [%14+-16]\n"
        "if (%0 == 0) goto .Lwave_note%=\n"
        "%0 = [%5+0]\n"
        "goto .Lwave_run%=\n"
        ".Lwave_note%=:\n"
        "%0 = [%14+0]\n"
        "%1 = [%2++=4]\n"
        "%3 = [%14+4]\n"
        "%6 = %1 * %0 (f) #\n%4 = [%14+-24]\n"
        "%6 = %6 * %3 (f) #\n%0 = [%14+-44]\n"
        "%6 = fmax(%6, %4) #\n%1 = [%2+36]\n"
        "%6 = fmin(%6, %0) #\n%13 = [%14+-52]\n"
        "%7 = %6 + %6 (f) #\n%3 = [%14+-20]\n"
        "%7 = %13 - %7 (f) #\n[%14+-16] = %2\n"
        "%3 = %6 * %3 (f) #\n%4 = [%5+4]\n"
        "%3 = %13 / %3 (f) #\n%0 = [%5+8]\n"
        "%7 = %1 * %7 (f) #\n%1 = [%14+-48]\n"
        "%7 = %7 * %3 (f) #\n%2 = [%14+-36]\n"
        "%6 = %6 * %1 (f) #\n[%14+-8] = %4\n"
        "%6 = %6 - %4 (f) #\n[%14+-4] = %0\n"
        "%7 = %7 - %0 (f) #\n[%14+-32] = %0\n"
        "%6 = %6 / %2 (f) #\n%1 = [%5+12]\n"
        "%7 = %7 / %2 (f) #\n%3 = [%14+16]\n"
        "%8 = %4 + %6 (f) #\n%0 = [%5+0]\n"
        "if (%8 == %4) %{\n%6 = 0\n%}\n"
        "%2 = %6\n"
        "%13 = %7 #\n[%14+-64] = %2\n"
        "[%14+-60] = %13\n"
        "if (%1 != %3) goto .Lwave_miss%=\n"
        ".Lwave_run%=:\n"
        "%6 = %0 #\n%1 = [%5+4]\n"
        "%2 = [%5+16]\n"
        "%7 = %1 #\n%3 = [%5+20]\n"
        "%8 = %2 #\n%0 = [%5+24]\n"
        "%9 = %3 #\n%4 = [%14+-52]\n"
        "%10 = %0 #\n%1 = [%14+-48]\n"
        "%12 = fmin(%7, %4) #\n%3 = [%14+-12]\n"
        "%15 = %1 #\n%13 = [%14+28]\n"
        "%11 = %3 #\n%0 = [%14+32]\n"
        "%5 = %14 + 40 #\n%3 = [%14+-64]\n"
        "if ((%11 & 1) != 0) %{\n%13 = %0\n%}\n"
        "if (%3 != 0) goto .Lwave_glide%=\n"
        "%6 = %6 + %7 (f)\n"
        PLAITS_WAVE_LOOK("0", "", "", "")
        ".Lwave_group%=:\n"
        PLAITS_WAVE_FRAME("1", "%10", "%11", "\n")
        PLAITS_WAVE_FRAME("2", "%11", "%10", PLAITS_WAVE_STORE)
        PLAITS_WAVE_FRAME("3", "%10", "%11", PLAITS_WAVE_STORE)
        PLAITS_WAVE_READ("%11", "%10", PLAITS_WAVE_STORE, PLAITS_WAVE_SAVE)
        "%1 = [%5+0]\n"
        "if (%1 == 0) goto .Lwave_last%=\n"
        PLAITS_WAVE_REST("6", "%11", "%10")
        "[%13++=4] = %4\n"
        "goto .Lwave_group%=\n"
        ".Lwave_glide%=:\n"
        PLAITS_WAVE_GLIDE("4", "%10", "%11", "\n", "\n")
        PLAITS_WAVE_GLIDE("5", "%11", "%10", PLAITS_WAVE_STORE,
                          " #\n%1 = [%5+0]\n")
        "[%13++=4] = %4\n"
        "if (%1 != 0) goto .Lwave_glide%=\n"
        "%2 = %6\n"
        "[%14+-28] = %2\n"
        "goto .Lwave_end%=\n"
        ".Lwave_wrap4%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase4%=\n"
        ".Lwave_wrap5%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase5%=\n"
        ".Lwave_wrap0%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase0%=\n"
        ".Lwave_wrap6%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase6%=\n"
        ".Lwave_wrap1%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase1%=\n"
        ".Lwave_wrap2%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase2%=\n"
        ".Lwave_wrap3%=:\n"
        "%6 = %6 - %15 (f)\n"
        "goto .Lwave_phase3%=\n"
        ".Lwave_last%=:\n"
        PLAITS_WAVE_A("%11", "%10") PLAITS_WAVE_B("%11", "%10")
        PLAITS_WAVE_C("%11", "%10") PLAITS_WAVE_FILTER("%11", "%10")
        "[%13++=4] = %4\n"
        ".Lwave_end%=:\n"
        "%5 = [%14+8]\n"
        "%0 = %8 #\n%2 = [%14+-28]\n"
        "%1 = %9 #\n%3 = [%14+-32]\n"
        "%4 = %10 #\n%13 = [%14+-8]\n"
        "%2 = %7 #\n[%5+0] = %2\n"
        "%7 = %7 ^ %13 #\n[%5+8] = %3\n"
        "%11 = %3 #\n%13 = [%14+-4]\n"
        "[%5+4] = %2\n"
        "%11 = %11 ^ %13 #\n%13 = [%14+-40]\n"
        "%7 = %7 | %11 #\n[%5+16] = %0\n"
        "%7 = %7 | %13 #\n%0 = [%14+-12]\n"
        "%3 = %7 #\n%2 = [%14+36]\n"
        "%0 = %0 >> 1 #\n[%5+20] = %1\n"
        "[%5+12] = %2\n"
        "%5 = %5 + 28 #\n[%5+24] = %4\n"
        "[%14+-40] = %3\n"
        "[%14+8] = %5\n"
        "[%14+-12] = %0\n"
        "%2 = [%14+-16]\n"
        "if (%0 != 1) goto .Lwave_note%=\n"
        "%0 = 0\n"
        "goto .Lwave_out%=\n"
        ".Lwave_miss%=:\n"
        "%0 = 1\n"
        ".Lwave_out%=:\n"
        : "+&w"(ready), "=&w"(q), "=&w"(r), "=&w"(s), "=&w"(u), "=&w"(v),
          "=&r"(phase), "=&r"(f0), "=&r"(lp), "=&r"(d_lp), "=&r"(d_prev),
          "=&r"(t), "=&r"(cutoff), "=&w"(out), "+&w"(center), "=&r"(period)
        : : "cc", "memory");
#undef PLAITS_WAVE_STORE
#undef PLAITS_WAVE_FRAME
#undef PLAITS_WAVE_REST
#undef PLAITS_WAVE_FILTER
#undef PLAITS_WAVE_C
#undef PLAITS_WAVE_B
#undef PLAITS_WAVE_A
#undef PLAITS_WAVE_READ
#undef PLAITS_WAVE_LOOK
#undef PLAITS_WAVE_GLIDE
#undef PLAITS_WAVE_MIX
#undef PLAITS_WAVE_SAVE
#undef PLAITS_WAVE_NEXT
    return ready;
  }

  // The same two waves with all ramps at rest.
  void RenderHeldWaves(
      const Cell* cells, float* __restrict out, size_t size) {
    const int index = static_cast<int>(waveform_);
    struct {
      uint32_t unused[4];
      float period;
      uint32_t unused2;
      const Cell* cells;
      float frames, amp, wave;
    } k;
    k.period = float(kTableSize);
    k.cells = cells;
    k.amp = amplitude_;
    k.wave = waveform_ - float(index);
    float phase = phase_, lp = lp_, d_lp = diff_lp_, d_prev = diff_previous_;
    const void* waves = &k;
    size >>= 1;
    float p, q, r, s, u, v, t;
#define PLAITS_WAVE_FRAME(n, prev, next, store) \
        "%6 = %6 + %14 (f)" store \
        "iff (%6 >= %5) goto .Lheld_wrap" n "%=\n" \
        ".Lheld_phase" n "%=:\n" \
        "%0 = ftoi(%6) (trunc) #\n%2 = [%12+24]\n" \
        "%0 = %0 << 4 #\n%1 = [%12+36]\n" \
        "%2 = %2 + %0 #\n%5 = [%12+16]\n" \
        next " = ftof(%6) (trunc) #\n%0 = [%2+0]\n" \
        next " = %6 - " next " (f) #\n%4 = [%2+8]\n" \
        "%3 = [%2+12]\n" \
        "%2 = [%2+4]\n" \
        "%3 = %3 * " next " (f)\n" \
        "%2 = %2 * " next " (f)\n" \
        "%4 = %4 + %3 (f)\n" \
        "%0 = %0 + %2 (f)\n" \
        "%4 = %4 - %0 (f)\n" \
        "%4 = %4 * %1 (f)\n" \
        next " = %0 + %4 (f)\n" \
        prev " = " next " - " prev " (f)\n" \
        prev " = " prev " - %8 (f)\n" \
        prev " = " prev " * %15 (f)\n" \
        "%8 = %8 + " prev " (f)\n" \
        prev " = %8 - %7 (f) #\n%2 = [%12+32]\n" \
        prev " = " prev " * %15 (f) #\n%0 = [%11+0]\n" \
        "%7 = %7 + " prev " (f)\n" \
        "%2 = %2 * %7 (f)\n" \
        "%0 = %0 + %2 (f)\n"
    __asm__ volatile(
        "%5 = [%12+16]\n"
        ".Lheld_pair%=:\n"
        PLAITS_WAVE_FRAME("0", "%9", "%10", "\n")
        PLAITS_WAVE_FRAME("1", "%10", "%9", " #\n[%11++=4] = %0\n")
        "%13 = %13 + -1 #\n[%11++=4] = %0\n"
        "if (%13 != 0) goto .Lheld_pair%=\n"
        "goto .Lheld_end%=\n"
        ".Lheld_wrap0%=:\n"
        "%6 = %6 - %5 (f)\n"
        "goto .Lheld_phase0%=\n"
        ".Lheld_wrap1%=:\n"
        "%6 = %6 - %5 (f)\n"
        "goto .Lheld_phase1%=\n"
        ".Lheld_end%=:\n"
        : "=&w"(p), "=&w"(q), "=&w"(r), "=&w"(s), "=&w"(u), "=&w"(v),
          "+&r"(phase), "+&r"(lp), "+&r"(d_lp), "+&r"(d_prev),
          "=&r"(t), "+&w"(out), "+&w"(waves), "+&r"(size)
        : "r"(frequency_), "r"(FiniteMin(frequency_, 1.0f))
        : "cc", "memory");
#undef PLAITS_WAVE_FRAME
    phase_ = phase;
    lp_ = lp;
    diff_lp_ = d_lp;
    diff_previous_ = d_prev;
  }

  // Only the first wave, also at rest. Each frame advances the phase for the
  // next one. The last advance is discarded.
  void RenderFirstWave(
      const Cell* table, float* __restrict out, size_t size) {
    const float f0 = frequency_;
    float phase = phase_ + f0;
    float lp = lp_, d_lp = diff_lp_, d_prev = diff_previous_;
    size /= kFirstWaveFrames;
    float p, r, u, next, t;
// The cell of the following frame is found while the filters run, so that no
// load waits for its address.
#define PLAITS_WAVE_FRAME(n, phase, following, prev, next, store) \
        next " = ftof(" phase ") (trunc) #\n%0 = [%1+0]\n" \
        next " = " phase " - " next " (f) #\n%1 = [%1+4]\n" \
        following " = " phase " + %11 (f)" store \
        "%1 = %1 * " next " (f)\n" \
        next " = %0 + %1 (f)\n" \
        "iff (" following " >= %14) goto .Lfirst_wrap" n "%=\n" \
        ".Lfirst_phase" n "%=:\n" \
        prev " = " next " - " prev " (f)\n" \
        "%0 = ftoi(" following ") (trunc)\n" \
        prev " = " prev " - %7 (f)\n" \
        "%0 = %0 << 4\n" \
        prev " = " prev " * %12 (f)\n" \
        "%1 = %13 + %0\n" \
        "%7 = %7 + " prev " (f)\n" \
        prev " = %7 - %6 (f)\n" \
        prev " = " prev " * %12 (f) #\n%2 = [%9+0]\n" \
        "%6 = %6 + " prev " (f)\n" \
        prev " = %15 * %6 (f)\n" \
        "%2 = %2 + " prev " (f)\n"
    __asm__ volatile(
        "iff (%5 >= %14) goto .Lfirst_wrap4%=\n"
        ".Lfirst_phase4%=:\n"
        "%0 = ftoi(%5) (trunc)\n"
        "%0 = %0 << 4\n"
        "%1 = %13 + %0\n"
        ".Lfirst_run%=:\n"
        PLAITS_WAVE_FRAME("0", "%5", "%3", "%8", "%4", "\n")
        PLAITS_WAVE_FRAME("1", "%3", "%5", "%4", "%8", " #\n[%9++=4] = %2\n")
        PLAITS_WAVE_FRAME("2", "%5", "%3", "%8", "%4", " #\n[%9++=4] = %2\n")
        PLAITS_WAVE_FRAME("3", "%3", "%5", "%4", "%8", " #\n[%9++=4] = %2\n")
        "%10 = %10 + -1 #\n[%9++=4] = %2\n"
        "if (%10 != 0) goto .Lfirst_run%=\n"
        "goto .Lfirst_end%=\n"
        ".Lfirst_wrap0%=:\n"
        "%3 = %3 - %14 (f)\n"
        "goto .Lfirst_phase0%=\n"
        ".Lfirst_wrap1%=:\n"
        "%5 = %5 - %14 (f)\n"
        "goto .Lfirst_phase1%=\n"
        ".Lfirst_wrap2%=:\n"
        "%3 = %3 - %14 (f)\n"
        "goto .Lfirst_phase2%=\n"
        ".Lfirst_wrap3%=:\n"
        "%5 = %5 - %14 (f)\n"
        "goto .Lfirst_phase3%=\n"
        ".Lfirst_wrap4%=:\n"
        "%5 = %5 - %14 (f)\n"
        "goto .Lfirst_phase4%=\n"
        ".Lfirst_end%=:\n"
        : "=&w"(p), "=&w"(r), "=&w"(u), "=&r"(next), "=&r"(t),
          "+&r"(phase), "+&r"(lp), "+&r"(d_lp), "+&r"(d_prev),
          "+&w"(out), "+&r"(size)
        : "r"(f0), "r"(FiniteMin(f0, 1.0f)), "r"(table),
          "r"(float(kTableSize)), "r"(amplitude_)
        : "cc", "memory");
#undef PLAITS_WAVE_FRAME
    phase_ = next;
    lp_ = lp;
    diff_lp_ = d_lp;
    diff_previous_ = d_prev;
  }
#endif

  float phase_;
  float frequency_;
  float amplitude_;
  float waveform_;
  float lp_;
  float diff_lp_;
  float diff_previous_;
};

class ChordEngine : public Engine {
 public:
  ChordEngine() { }
  ~ChordEngine() { }
  
  virtual void Init(stmlib::BufferAllocator* allocator);
  virtual void Reset();
  virtual void LoadUserData(const uint8_t* user_data) { }
  virtual void Render(const EngineParameters& parameters,
      float* out,
      float* aux,
      size_t size,
      bool* already_enveloped);

 private:
  int ComputeChordInversion(
      float inversion,
      float* ratios,
      float* amplitudes);
  
  bool RenderWaves(
      const float* notes,
      int first,
      int last,
      int aux_note_mask,
      float* out,
      float* aux,
      size_t size);

  StringSynthOscillator divide_down_voice_[kChordNumVoices];
  ChordWavetableVoice wavetable_voice_[kChordNumVoices];
  ChordBank chords_;
  
  ChordWavetableVoice::Cache* cache_;
  bool settled_;
  static_assert(kChordNumVoices <= 8, "one bit per chord voice");
  uint8_t settled_aux_;
  uint8_t settled_wave_;
  uint8_t settled_divide_;
  float note_;
  float f0_;
  // SmoothAndSet takes these two together.
  float morph_lp_;
  float timbre_lp_;
  
  DISALLOW_COPY_AND_ASSIGN(ChordEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_CHORD_ENGINE_H_
