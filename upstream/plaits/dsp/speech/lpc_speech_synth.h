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

#ifndef PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_H_
#define PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_H_

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/polyblep.h"

#include "plaits/dsp/dsp.h"
#include "plaits/resources.h"

namespace plaits {

const int kLPCOrder = 10;

const float kLPCSpeechSynthDefaultF0 = 100.0f;

class LPCSpeechSynth {
 public:
  LPCSpeechSynth() { }
  ~LPCSpeechSynth() { }

  struct Frame {
    // 14 bytes.
    uint8_t energy;
    uint8_t period;
    int16_t k0;
    int16_t k1;
    int8_t k2;
    int8_t k3;
    int8_t k4;
    int8_t k5;
    int8_t k6;
    int8_t k7;
    int8_t k8;
    int8_t k9;
  };

  void Init();
  
  float ExcitationFrequency(float prosody_amount, float pitch_shift) const;

  float GenerateSample(float f, float* excitation);
  inline void RenderSample(float f, float* excitation, float* output) {
    *output = GenerateSample(f, excitation);
  }

  void Render(
      float prosody_amount,
      float pitch_shift,
      float* excitation,
      float* output,
      size_t size) {
    const float f = ExcitationFrequency(prosody_amount, pitch_shift);
    while (size--) {
      RenderSample(f, excitation++, output++);
    }
  }
  
  void PlayFrame(const Frame* frames, float frame, bool interpolate) {
    MAKE_INTEGRAL_FRACTIONAL(frame);
    
    if (!interpolate) {
      frame_fractional = 0.0f;
    }
    PlayFrame(
        frames[frame_integral],
        frames[frame_integral + (interpolate ? 1 : 0)],
        frame_fractional);
  }

 private:
  friend class LPCSpeechSynthController;
  __attribute__((always_inline)) float GenerateWithState(
      float f, uint32_t* rng, float* excitation);

  void PlayFrame(const Frame& f1, const Frame& f2, float blend);
  
  template <int scale, typename X>
  float BlendCoefficient(X a, X b, float blend) {
    float a_f = static_cast<float>(a) / float(scale);
    float b_f = static_cast<float>(b) / float(scale);
    return a_f + (b_f - a_f) * blend;
  }
  
  float phase_;
  float frequency_;
  float noise_energy_;
  float pulse_energy_;
  
  float next_sample_;
  int excitation_pulse_sample_index_;

  float k_[kLPCOrder];
  float s_[kLPCOrder + 1];

  DISALLOW_COPY_AND_ASSIGN(LPCSpeechSynth);
};

inline float LPCSpeechSynth::GenerateWithState(
    float f, uint32_t* rng, float* excitation) {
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

    this_sample += -discontinuity * stmlib::ThisBlepSample(reset_time);
    next_sample += -discontinuity * stmlib::NextBlepSample(reset_time);

    excitation_pulse_sample_index_ = reset_sample;
  }

  // As in Random::GetSample, each excitation takes exactly one draw.
  *rng = *rng * 1664525u + 1013904223u;
  float input = static_cast<int16_t>(*rng >> 16) > 0
      ? noise_energy_ : -noise_energy_;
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

};  // namespace plaits

#endif  // PLAITS_DSP_SPEECH_LPC_SPEECH_SYNTH_H_
