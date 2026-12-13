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
 public:
  void Init() {
    phase_ = 0.0f;
    frequency_ = 0.0f;
    amplitude_ = 0.0f;
    waveform_ = 0.0f;
    lp_ = 0.0f;
    diff_lp_ = 0.0f;
    diff_previous_ = 0.0f;
  }

  void RenderSettled(const int16_t* const* wavetable, float* out, size_t size) {
    RenderImpl<true, true>(0.0f, 0.0f, 0.0f, wavetable, out, size);
  }

  bool RenderChord(
      float frequency,
      float amplitude,
      float waveform,
      const int16_t* const* wavetable,
      float* __restrict out,
      size_t size) {
    if (waveform == 0.0f && waveform_ == 0.0f) {
      return RenderImpl<true>(frequency, amplitude, waveform, wavetable, out, size);
    } else {
      return RenderImpl<false>(frequency, amplitude, waveform, wavetable, out, size);
    }
  }

 private:
  static const size_t kTableSize = 128;
  static const size_t kNumWaves = 15;

  static inline float InterpolateWave(
      const int16_t* table, int i, float f) {
    // A signed 16-bit pair and their difference fit exactly in a float.
    // Subtract before conversion to shorten the FP dependency chain.
    table += i;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Address both neighboring halfwords from the same base register.
    __asm__("" : "+r"(table));
#endif
    const int32_t a = table[0];
    return float(a) + float(int32_t(table[1]) - a) * f;
  }

  template<bool first_wave_only, bool settled = false>
  __attribute__((always_inline)) inline bool RenderImpl(
      float frequency,
      float amplitude,
      float waveform,
      const int16_t* const* wavetable,
      float* __restrict out,
      size_t size) {
    frequency = FiniteClamp(frequency, 0.0000001f, kMaxFrequency);
    amplitude *= 1.0f - 2.0f * frequency;
    amplitude *= 1.0f / (frequency * 131072.0f);

    const float frames = static_cast<float>(size);
    // Phase and frequency are in table samples. Scaling by 128 is exact
    // and removes two multiplications from each iteration.
    float f0 = frequency_;
    const float f0_step = (frequency * float(kTableSize) - f0) / frames;
    float amp = amplitude_;
    const float amp_step = (amplitude - amp) / frames;
    float wave = waveform_;
    const float wave_target = waveform * float(kNumWaves - 1.0001f);
    const float wave_step = (wave_target - wave) / frames;

    const int16_t* first = first_wave_only && size ? wavetable[0] : nullptr;
    float lp = lp_;
    float phase = phase_;
    float d_lp = diff_lp_;
    float d_prev = diff_previous_;
    const int index = first_wave_only ? 0 : static_cast<int>(wave);
    const auto render = [&](bool same_pair) __attribute__((always_inline)) {
      const int16_t* left = same_pair ? wavetable[index] : nullptr;
      const int16_t* right = same_pair ? wavetable[index + 1] : nullptr;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      float feedback = d_lp + d_prev;
#endif
      while (size--) {
        if (!settled) f0 += f0_step;
        const float cutoff = FiniteMin(f0, 1.0f);

        phase += f0;
        if (__builtin_expect(phase >= float(kTableSize), 0)) {
          phase -= float(kTableSize);
        }

        const float p = phase;
        MAKE_INTEGRAL_FRACTIONAL(p);

        float sample;
        if (first_wave_only) {
          sample = InterpolateWave(first, p_integral, p_fractional);
        } else {
          if (!settled) wave += wave_step;
          const float w = wave;
          const int w_integral = same_pair ? index : static_cast<int>(w);
          const float w_fractional = w - float(w_integral);
          const float x0 = InterpolateWave(
              same_pair ? left : wavetable[w_integral], p_integral, p_fractional);
          const float x1 = InterpolateWave(
              same_pair ? right : wavetable[w_integral + 1], p_integral, p_fractional);
          sample = x0 + (x1 - x0) * w_fractional;
        }

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // R3 already rounds the sum of both feedback terms first.
        // Carry it into the next step without extending its critical path.
        d_lp += cutoff * (sample - feedback);
        feedback = d_lp + sample;
        __asm__("" : "+r"(feedback));
#else
        d_lp += cutoff * ((sample - d_prev) - d_lp);
#endif
        d_prev = sample;
        lp += cutoff * (d_lp - lp);
        if (!settled) amp += amp_step;
        *out++ += amp * lp;
      }
    };
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Between two interior points in the same table cell only the
    // fraction changes. At wave indices below 15, the accumulated
    // rounding error in 24 steps stays below 0.0001. Keep the ordinary
    // index conversion near an endpoint and for longer blocks.
    const float low = float(index);
    if (!first_wave_only && size <= kMaxBlockSize &&
        wave_target >= low + 0.0001f && wave_target <= low + 0.9999f) {
      render(true);
    } else
#endif
    {
      render(false);
    }
    // A constant increment moves monotonically until it stops rounding
    // to a new value. Only reuse the single-wave case, which has no
    // additional waveform interpolation history to update.
    const bool fixed = settled || (first_wave_only &&
        f0 == frequency_ && amp == amplitude_ && wave == waveform_);
    frequency_ = f0;
    amplitude_ = amp;
    waveform_ = wave;
    lp_ = lp;
    phase_ = phase;
    diff_lp_ = d_lp;
    diff_previous_ = d_prev;
    return fixed;
  }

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
  
  StringSynthOscillator divide_down_voice_[kChordNumVoices];
  ChordWavetableVoice wavetable_voice_[kChordNumVoices];
  ChordBank chords_;
  
  size_t settled_size_;
  float settled_note_;
  float settled_morph_;
  int settled_chord_;
  float settled_timbre_;
  int settled_aux_;
  int settled_wave_;
  int settled_divide_;
  float morph_lp_;
  float timbre_lp_;
  
  DISALLOW_COPY_AND_ASSIGN(ChordEngine);
};

}  // namespace plaits

#endif  // PLAITS_DSP_ENGINE_CHORD_ENGINE_H_