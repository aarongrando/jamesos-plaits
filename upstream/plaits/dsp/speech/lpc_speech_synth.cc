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
// LPC10 speech synth.

#include "plaits/dsp/speech/lpc_speech_synth.h"

#include <algorithm>

#include "stmlib/utils/random.h"

#include "plaits/dsp/oscillator/oscillator.h"
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

void LPCSpeechSynth::Init() {
  phase_ = 0.0f;
  frequency_ = 0.0125f;
  noise_energy_ = 0.0f;
  pulse_energy_ = 0.0f;

  next_sample_ = 0.0f;
  excitation_pulse_sample_index_ = 0;

  fill(&k_[0], &k_[kLPCOrder], 0);
  fill(&s_[0], &s_[kLPCOrder + 1], 0);
}

float LPCSpeechSynth::ExcitationFrequency(float prosody_amount, float pitch_shift) const {
  const float base_f0 = kLPCSpeechSynthDefaultF0 / 8000.0f;
  float d = frequency_ - base_f0;
  float f = (base_f0 + d * prosody_amount) * pitch_shift;
  CONSTRAIN(f, 0.0f, 0.5f);
  return f;
}

float LPCSpeechSynth::GenerateSample(float f, float* excitation) {
  phase_ += f;

  float this_sample = next_sample_;
  float next_sample = 0.0f;

  if (phase_ >= 1.0f) {
    phase_ -= 1.0f;
    float reset_time = phase_ / f;
    int reset_sample = static_cast<int>(32.0f * reset_time);

    float discontinuity = 0.0f;
    if (excitation_pulse_sample_index_ < LUT_LPC_EXCITATION_PULSE_SIZE) {
      excitation_pulse_sample_index_ -= reset_sample;
      int8_t s = lut_lpc_excitation_pulse[excitation_pulse_sample_index_];
      discontinuity = static_cast<float>(s) / 128.0f * pulse_energy_;
    }

    this_sample += -discontinuity * ThisBlepSample(reset_time);
    next_sample += -discontinuity * NextBlepSample(reset_time);

    excitation_pulse_sample_index_ = reset_sample;
  }

  float input = Random::GetSample() > 0 ? noise_energy_ : -noise_energy_;
  if (excitation_pulse_sample_index_ < LUT_LPC_EXCITATION_PULSE_SIZE) {
    int8_t s = lut_lpc_excitation_pulse[excitation_pulse_sample_index_];
    next_sample += static_cast<float>(s) / 128.0f * pulse_energy_;
    excitation_pulse_sample_index_ += 32;
  }
  input += this_sample;
  input *= 1.5f;

  // Each descending stage consumes its old delay before the next stage
  // overwrites it. Update the backward wave as soon as its forward wave
  // is available, so the ten intermediate errors need not stay live.
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static_assert(kLPCOrder == 10, "ten lattice stages");
  float error = input, a, b, u, v;
  // Alternate the two delay/coefficient pairs. By the time a stage writes
  // its backward wave the next one has already read the old delay.
#define FM1_LPC_WRITE(at, x) " #\n[%[s]+" #at "] = " x
#define FM1_LPC_STAGE(x, y, k, t, below, write) \
      t " = " x " * " k " (f)" write "\n" \
      "%[e] = %[e] - " t " (f) #\n" \
      y " = [%[s]+" #below "]\n" \
      k " = " k " * %[e] (f) #\n" \
      t " = [%[k]+" #below "]\n" \
      x " = " x " + " k " (f)\n"
#define FM1_LPC_A(n, store) FM1_LPC_STAGE("%[a]", "%[b]", "%[u]", "%[v]", n, store)
#define FM1_LPC_B(n, store) FM1_LPC_STAGE("%[b]", "%[a]", "%[v]", "%[u]", n, store)
  __asm__ volatile(
      "%[b] = [%[s]+36]\n"
      "%[v] = [%[k]+36]\n"
      "%[a] = [%[s]+32]\n"
      "%[v] = %[v] * %[b] (f) #\n"
      "%[u] = [%[k]+32]\n"
      "%[e] = %[e] - %[v] (f)\n"
      FM1_LPC_A(28, "")
      FM1_LPC_B(24, FM1_LPC_WRITE(36, "%[a]"))
      FM1_LPC_A(20, FM1_LPC_WRITE(32, "%[b]"))
      FM1_LPC_B(16, FM1_LPC_WRITE(28, "%[a]"))
      FM1_LPC_A(12, FM1_LPC_WRITE(24, "%[b]"))
      FM1_LPC_B(8, FM1_LPC_WRITE(20, "%[a]"))
      FM1_LPC_A(4, FM1_LPC_WRITE(16, "%[b]"))
      FM1_LPC_B(0, FM1_LPC_WRITE(12, "%[a]"))
      "%[v] = %[u] * %[a] (f)" FM1_LPC_WRITE(8, "%[b]") "\n"
      "%[e] = %[e] - %[v] (f)\n"
      : [e] "+&r"(error), [a] "=&w"(a), [b] "=&w"(b),
        [u] "=&w"(u), [v] "=&w"(v)
      : [s] "w"(s_), [k] "w"(k_)
      : "memory", "cc");
#undef FM1_LPC_A
#undef FM1_LPC_B
#undef FM1_LPC_STAGE
#undef FM1_LPC_WRITE
  error = FiniteClamp(error, -2.0f, 2.0f);
  s_[1] = a + u * error;
  s_[0] = error;
#else
  float error = input - k_[9] * s_[9];
  for (int i = 8; i > 0; --i) {
    error -= k_[i] * s_[i];
    s_[i + 1] = s_[i] + k_[i] * error;
  }
  error -= k_[0] * s_[0];
  error = FiniteClamp(error, -2.0f, 2.0f);
  s_[1] = s_[0] + k_[0] * error;
  s_[0] = error;
#endif

  *excitation = input;
  next_sample_ = next_sample;
  return error;
}

PLAITS_COMPACT void LPCSpeechSynth::PlayFrame(const Frame& f1, const Frame& f2, float blend) {
  float frequency_1 = f1.period == 0
      ? frequency_
      : 1.0f / static_cast<float>(f1.period);
  float frequency_2 = f2.period == 0
      ? frequency_
      : 1.0f / static_cast<float>(f2.period);
  frequency_ = frequency_1 + (frequency_2 - frequency_1) * blend;
  
  float energy_1 = static_cast<float>(f1.energy) / 256.0f;
  float energy_2 = static_cast<float>(f2.energy) / 256.0f;
  float noise_energy_1 = f1.period == 0 ? energy_1 : 0.0f;
  float noise_energy_2 = f2.period == 0 ? energy_2 : 0.0f;
  noise_energy_ = noise_energy_1 + (noise_energy_2 - noise_energy_1) * blend;

  float pulse_energy_1 = f1.period != 0 ? energy_1 : 0;
  float pulse_energy_2 = f2.period != 0 ? energy_2 : 0;
  pulse_energy_ = pulse_energy_1 + (pulse_energy_2 - pulse_energy_1) * blend;
  
  k_[0] = BlendCoefficient<32768>(f1.k0, f2.k0, blend);
  k_[1] = BlendCoefficient<32768>(f1.k1, f2.k1, blend);
  k_[2] = BlendCoefficient<128>(f1.k2, f2.k2, blend);
  k_[3] = BlendCoefficient<128>(f1.k3, f2.k3, blend);
  k_[4] = BlendCoefficient<128>(f1.k4, f2.k4, blend);
  k_[5] = BlendCoefficient<128>(f1.k5, f2.k5, blend);
  k_[6] = BlendCoefficient<128>(f1.k6, f2.k6, blend);
  k_[7] = BlendCoefficient<128>(f1.k7, f2.k7, blend);
  k_[8] = BlendCoefficient<128>(f1.k8, f2.k8, blend);
  k_[9] = BlendCoefficient<128>(f1.k9, f2.k9, blend);
}

}  // namespace plaits
