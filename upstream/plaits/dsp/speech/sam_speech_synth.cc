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
// SAM-inspired speech synth (as used in Shruthi/Ambika/Braids).

#include "plaits/dsp/speech/sam_speech_synth.h"

#include <algorithm>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"

#include "plaits/dsp/oscillator/sine_oscillator.h"
#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/dsp/dsp.h"  // plaits_config.h
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

void SAMSpeechSynth::Init() {
  phase_ = 0.0f;
  frequency_ = 0.0f;
  pulse_next_sample_ = 0.0f;
  pulse_lp_ = 0.0f;
  
  fill(&formant_phase_[0], &formant_phase_[3], 0);
  consonant_samples_ = 0;
  consonant_index_ = 0.0f;
}

// Phoneme data

/* static */
const SAMSpeechSynth::Phoneme SAMSpeechSynth::phonemes_[] = {
  { { { 60, 15 }, { 90, 13 }, { 200, 1 } } },
  { { { 40, 13 }, { 114, 12 }, { 139, 6 } } },
  { { { 33, 14 }, { 155, 12 }, { 209, 7 } } },
  { { { 22, 13 }, { 189, 10 }, { 247, 8 } } },
  { { { 51, 15 }, { 99, 12 }, { 195, 1 } } },
  { { { 29, 13 }, { 65, 8 }, { 180, 0 } } },
  { { { 13, 12 }, { 103, 3 }, { 182, 0 } } },
  { { { 20, 15 }, { 114, 3 }, { 213, 0 } } },
  { { { 13, 7 }, { 164, 3 }, { 222, 14 } } },
  { { { 13, 9 }, { 121, 9 }, { 254, 0 } } },
  { { { 40, 12 }, { 112, 10 }, { 114, 5 } } },
  { { { 24, 13 }, { 54, 8 }, { 157, 0 } } },
  { { { 33, 14 }, { 155, 12 }, { 166, 7 } } },
  { { { 36, 14 }, { 83, 8 }, { 249, 1 } } },
  { { { 40, 14 }, { 114, 12 }, { 139, 6 } } },
  { { { 13, 5 }, { 58, 5 }, { 182, 5 } } },
  { { { 13, 7 }, { 164, 10 }, { 222, 14 } } },
  { { { 13, 7 }, { 164, 10 }, { 222, 14 } } }  // GUARD
};

/* static */
const float SAMSpeechSynth::formant_amplitude_lut[] = {
  0.03125000f,  0.03756299f,  0.04515131f,  0.05427259f,  0.06523652f,
  0.07841532f,  0.09425646f,  0.11329776f,  0.13618570f,  0.16369736f,
  0.19676682f,  0.23651683f,  0.28429697f,  0.34172946f,  0.41076422f,
  0.49374509f
};

PLAITS_COMPACT void SAMSpeechSynth::InterpolatePhonemeData(
  float phoneme,
  float formant_shift,
  uint32_t* formant_frequency,
  float* formant_amplitude) {
  MAKE_INTEGRAL_FRACTIONAL(phoneme);

  const Phoneme& p_1 = phonemes_[phoneme_integral];
  const Phoneme& p_2 = phonemes_[phoneme_integral + 1];

  formant_shift = 1.0f + formant_shift * 2.5f;
  for (int i = 0; i < kSAMNumFormants; ++i) {
    float f_1 = p_1.formant[i].frequency;
    float f_2 = p_2.formant[i].frequency;
    float f = f_1 + (f_2 - f_1) * phoneme_fractional;
    f *= 8.0f * formant_shift * 4294967296.0f / kSampleRate;
    formant_frequency[i] = static_cast<uint32_t>(f);
  
    float a_1 = formant_amplitude_lut[p_1.formant[i].amplitude];
    float a_2 = formant_amplitude_lut[p_2.formant[i].amplitude];
    formant_amplitude[i] = a_1 + (a_2 - a_1) * phoneme_fractional;
  }
}

void SAMSpeechSynth::Render(
    bool consonant,
    float frequency,
    float vowel,
    float formant_shift,
    float* excitation,
    float* output,
    size_t size) {
  if (frequency >= 0.0625f) {
    frequency = 0.0625f;
  }
  
  // SpeechEngine passes consonant = (trigger == TRIGGER_RISING_EDGE), which
  // is never true here: Voice::Render sets TRIGGER_HIGH with every rising
  // edge (plaits_config.h). Init zeroes consonant_samples_ and only a
  // consonant raises it.
  (void)consonant;
  const size_t consonant_samples = 0;
  
  float phoneme = consonant_samples
      ? (consonant_index_ + kSAMNumVowels)
      : vowel * (kSAMNumVowels - 1.0001f);

  uint32_t formant_frequency[kSAMNumFormants];
  float formant_amplitude[kSAMNumFormants];
  
  InterpolatePhonemeData(
      phoneme,
      formant_shift,
      formant_frequency,
      formant_amplitude);

  ParameterInterpolator fm(&frequency_, frequency, size);
  float pulse_next_sample = pulse_next_sample_;
  
  auto read = [](uint32_t phase) {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Keep the nine-bit cell intact for one indexed word load.
    uint32_t index = phase >> (32 - kSineLUTBits);
    __asm__("" : "+r"(index));
    return lut_sine[index];
#else
    return SineRaw(phase);
#endif
  };
  // Keep the oscillator and pulse states in registers across output stores.
  float phase = phase_;
  float pulse_lp = pulse_lp_;
  uint32_t p0 = formant_phase_[0];
  uint32_t p1 = formant_phase_[1];
  uint32_t p2 = formant_phase_[2];
  while (size--) {
    float pulse_this_sample = pulse_next_sample;
    pulse_next_sample = 0.0f;
    const float frequency = fm.Next();
    phase += frequency;
  
    if (__builtin_expect(phase >= 1.0f, 0)) {
      phase -= 1.0f;
      float t = phase / frequency;
      p0 = static_cast<uint32_t>(
          t * static_cast<float>(formant_frequency[0]));
      p1 = static_cast<uint32_t>(
          t * static_cast<float>(formant_frequency[1]));
      p2 = static_cast<uint32_t>(
          t * static_cast<float>(formant_frequency[2]));
      pulse_this_sample -= ThisBlepSample(t);
      pulse_next_sample -= NextBlepSample(t);
    } else {
      p0 += formant_frequency[0];
      p1 += formant_frequency[1];
      p2 += formant_frequency[2];
    }
    pulse_next_sample += phase;
    
    float d;
    {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Preserve the DC offset subtraction before the feedback subtraction.
#pragma clang fp reassociate(off)
#endif
      d = pulse_this_sample - 0.5f - pulse_lp;
    }
    pulse_lp += FiniteMin(16.0f * frequency, 1.0f) * d;
    *excitation++ = d;
  
    float s = 0;
    s += read(p0) * formant_amplitude[0];
    s += read(p1) * formant_amplitude[1];
    s += read(p2) * formant_amplitude[2];
    s *= (1.0f - phase);
    *output++ = s;
  }
  phase_ = phase;
  pulse_lp_ = pulse_lp;
  formant_phase_[0] = p0;
  formant_phase_[1] = p1;
  formant_phase_[2] = p2;
  pulse_next_sample_ = pulse_next_sample;
}

}  // namespace plaits
