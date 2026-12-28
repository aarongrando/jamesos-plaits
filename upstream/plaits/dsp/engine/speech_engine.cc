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
// Various flavours of speech synthesis.

#include "plaits/dsp/engine/speech_engine.h"

#include "plaits/dsp/speech/lpc_speech_synth_words.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void SpeechEngine::Init(BufferAllocator* allocator) {
  sam_speech_synth_.Init();
  naive_speech_synth_.Init();
  lpc_speech_synth_word_bank_.Init(
      word_banks_,
      LPC_SPEECH_SYNTH_NUM_WORD_BANKS,
      allocator);
  lpc_speech_synth_controller_.Init(&lpc_speech_synth_word_bank_);
  word_bank_quantizer_.Init(LPC_SPEECH_SYNTH_NUM_WORD_BANKS + 1, 0.1f, false);
  
  temp_aux_ = allocator->Allocate<float>(kSpeechRunSize);
  temp_out_ = allocator->Allocate<float>(kSpeechRunSize);
  prosody_amount_ = 0.0f;
  speed_ = 0.0f;
}

PLAITS_COLD_INIT_ATTR void SpeechEngine::Reset() {
  lpc_speech_synth_word_bank_.Reset();
}

PLAITS_COMPACT void SpeechEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t remaining,
    bool* already_enveloped) {
  const bool trigger_unpatched = false;  // Unreachable here; see plaits_config.h.
  const float f0 = NoteToFrequency(parameters.note);
  
  const float group = parameters.harmonics * 6.0f;
  
  // The voice renders gate transitions and the first control steps
  // separately. Only a change of LPC frame can split the settled run.
  const bool split = parameters.in_blocks && group > 1.0f;
  int trigger = parameters.trigger;
  do {
    size_t size = split
        ? lpc_speech_synth_controller_.LimitRun(remaining)
        : remaining;
    // Longer runs stay on the 12-frame grid as they pass through the mix.
    if (group <= 2.0f && size > kSpeechRunSize) size = kSpeechRunSize;
    // Interpolates between the 3 models: naive, SAM, LPC.
    if (group <= 2.0f) {
      *already_enveloped = false;

      float blend = group;
      if (group <= 1.0f) {
        naive_speech_synth_.Render(
            trigger == TRIGGER_RISING_EDGE,
            f0,
            parameters.morph,
            parameters.timbre,
            temp_aux_,
            aux,
            out,
            size);
      } else {
        lpc_speech_synth_controller_.Render(
            trigger_unpatched,
            trigger & TRIGGER_RISING_EDGE,
            -1,
            f0,
            0.0f,
            0.0f,
            parameters.morph,
            parameters.timbre,
            1.0f,
            aux,
            out,
            size);
        blend = 2.0f - blend;
      }

      sam_speech_synth_.Render(
          trigger == TRIGGER_RISING_EDGE,
          f0,
          parameters.morph,
          parameters.timbre,
          temp_aux_,
          temp_out_,
          size);

      blend *= blend * (3.0f - 2.0f * blend);
      blend *= blend * (3.0f - 2.0f * blend);
      for (size_t i = 0; i < size; ++i) {
        aux[i] += (temp_aux_[i] - aux[i]) * blend;
        out[i] += (temp_out_[i] - out[i]) * blend;
      }
    } else {
      // Change phonemes/words for LPC.
      const int word_bank = word_bank_quantizer_.Process(
          (group - 2.0f) * 0.275f) - 1;

      const bool replay_prosody = word_bank >= 0 && !trigger_unpatched;

      *already_enveloped = replay_prosody;

      lpc_speech_synth_controller_.Render(
          trigger_unpatched,
          trigger & TRIGGER_RISING_EDGE,
          word_bank,
          f0,
          prosody_amount_,
          speed_,
          parameters.morph,
          parameters.timbre,
          replay_prosody ? parameters.accent : 1.0f,
          aux,
          out,
          size);
    }
    out += size;
    aux += size;
    remaining -= size;
    // Only the first part of a divided run holds the onset.
    trigger &= ~TRIGGER_RISING_EDGE;
  } while (remaining);
  steady = true;
}

}  // namespace plaits
