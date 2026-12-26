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
// Main synthesis voice.

#ifndef PLAITS_DSP_VOICE_H_
#define PLAITS_DSP_VOICE_H_

#include "stmlib/stmlib.h"

#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/limiter.h"
#include "stmlib/utils/buffer_allocator.h"

#include "plaits/dsp/engine/additive_engine.h"
#include "plaits/dsp/engine/bass_drum_engine.h"
#include "plaits/dsp/engine/chord_engine.h"
#include "plaits/dsp/engine/engine.h"
#include "plaits/dsp/engine/fm_engine.h"
#include "plaits/dsp/engine/grain_engine.h"
#include "plaits/dsp/engine/hi_hat_engine.h"
#include "plaits/dsp/engine/modal_engine.h"
#include "plaits/dsp/engine/noise_engine.h"
#include "plaits/dsp/engine/particle_engine.h"
#include "plaits/dsp/engine/snare_drum_engine.h"
#include "plaits/dsp/engine/speech_engine.h"
#include "plaits/dsp/engine/string_engine.h"
#include "plaits/dsp/engine/swarm_engine.h"
#include "plaits/dsp/engine/virtual_analog_engine.h"
#include "plaits/dsp/engine/waveshaping_engine.h"
#include "plaits/dsp/engine/wavetable_engine.h"

#include "plaits/dsp/engine2/chiptune_engine.h"
#include "plaits/dsp/engine2/phase_distortion_engine.h"
#include "plaits/dsp/engine2/six_op_engine.h"
#include "plaits/dsp/engine2/string_machine_engine.h"
#include "plaits/dsp/engine2/virtual_analog_vcf_engine.h"
#include "plaits/dsp/engine2/wave_terrain_engine.h"

#include "plaits/dsp/envelope.h"

#include "plaits/dsp/fx/low_pass_gate.h"
#if FM1_PLAITS_DIRECT_OUTPUT
#include "plaits/dsp/fx/output_gate.h"
#endif
#include <new>

#ifndef FM1_PLAITS_VOICE_LEVEL_CACHE
#define FM1_PLAITS_VOICE_LEVEL_CACHE 0
#endif
#ifndef FM1_PLAITS_VOICE_DECAY_CACHE
#define FM1_PLAITS_VOICE_DECAY_CACHE 0
#endif

namespace plaits {

const int kMaxEngines = 24;
const int kMaxTriggerDelay = 8;
// Keep the reference 5-sample trigger lag at 48 kHz when an experiment builds
// Plaits at a different internal source rate.
const int kTriggerDelay =
    (5u * plaits::kSampleRateHz + 24000u) / 48000u;

class ChannelPostProcessor {
 public:
  ChannelPostProcessor() { }
  ~ChannelPostProcessor() { }
  
  void Init() {
    lpg_.Init();
    Reset();
  }
  
  void Reset() {
    limiter_.Init();
  }

  /* After blocks in which this channel was not processed: drop the stale
   * filter history, keep the prepared coefficients. */
  void Resume() {
    lpg_.ResetFilterState();
  }

#if FM1_PLAITS_DIRECT_OUTPUT
  void Limit(float pre_gain, float* in_out, size_t size) {
    const float peak = limiter_.peak();
    limiter_.set_peak(pre_gain == 1.0f
        ? LimitInPlace<true>(peak, 1.0f, in_out, size)
        : LimitInPlace<false>(peak, pre_gain, in_out, size));
  }
#endif

  bool PrepareLpgCoefficients(float frequency) {
    return lpg_.PrepareFilter(frequency);
  }

  void CopyLpgCoefficientsFrom(const ChannelPostProcessor& source) {
    lpg_.CopyPreparedFilterFrom(source.lpg_);
  }
  
  void Process(
      float gain,
      bool bypass_lpg,
      float low_pass_gate_gain,
      float low_pass_gate_frequency,
      float low_pass_gate_hf_bleed,
      float* in,
      short* out,
      size_t size,
      size_t stride,
      bool lpg_filter_prepared = false) {
    if (gain < 0.0f) {
      limiter_.Process(-gain, in, size);
    }
    const float post_gain = (gain < 0.0f ? 1.0f : gain) * -32767.0f;
    if (!bypass_lpg) {
      lpg_.Process(
          post_gain * low_pass_gate_gain,
          low_pass_gate_frequency,
          low_pass_gate_hf_bleed,
          in,
          out,
          size,
          stride,
          lpg_filter_prepared);
    } else {
      while (size--) {
        *out = stmlib::Clip16(1 + static_cast<int32_t>(*in++ * post_gain));
        out += stride;
      }
    }
  }
  
 private:
  stmlib::Limiter limiter_;
  LowPassGate lpg_;
  
  DISALLOW_COPY_AND_ASSIGN(ChannelPostProcessor);
};

struct Patch {
  float note;
  float harmonics;
  float timbre;
  float morph;
  float frequency_modulation_amount;
  float timbre_modulation_amount;
  float morph_modulation_amount;

  int engine;
  float decay;
  float lpg_colour;
};

struct Modulations {
  float engine;
  float note;
  float frequency;
  float harmonics;
  float timbre;
  float morph;
  float trigger;
  float level;

  bool frequency_patched;
  bool timbre_patched;
  bool morph_patched;
  bool trigger_patched;
  bool level_patched;
};

// char (*__foo)[sizeof(HiHatEngine)] = 1;


class Voice {
 public:
  Voice() { }
  ~Voice() { }
  
  struct Frame {
    short out;
    short aux;
  };
  
  void Init(stmlib::BufferAllocator* allocator);
  void ReloadUserData() {
    reload_user_data_ = true;
  }
  /* Outputs whose frames the caller will not read (ENGINE_SKIP_*). Their
   * Frame fields are left unwritten by Render. */
  void set_output_skip(uint8_t skip) { output_skip_ = skip; }
  uint8_t rendered_output_skip() const { return rendered_output_skip_; }
  void Render(
      const Patch& patch,
      const Modulations& modulations,
      Frame* frames,
      size_t size);
#if FM1_PLAITS_DIRECT_OUTPUT
  struct DirectRequest {
    float note;
    float harmonics;
    float timbre;
    float morph;
    int engine;
    uint32_t velocity;    // 0 .. 127
    uint32_t aux_mix;     // 0 (OUT only) .. 32767 (AUX only)
    size_t chunk;         // frames per engine call: 12 or 24
    bool gate;
    bool low_first;       // the first chunk rendered sees the gate low
    bool held = false;    // same four controls as the last rendered chunk
  };
  /* Write n mixed 16-bit samples. The controls hold for the whole request.
   * Returns the number of engine chunks rendered; frames of the last one
   * that were not needed stay queued for the next request. */
  uint32_t RenderDirect(const DirectRequest& request, int16_t* out, size_t n);
  uint32_t queued_frames() const { return raw_end_ - raw_position_; }
#endif
  /* Activate one integer-selected engine without advancing envelopes, trigger
   * delay, output samples, or model DSP state. */
  void PrepareEngine(int index);
  inline int active_engine() const { return previous_engine_index_; }
    
 private:
  Engine* ActivateEngine(int index);
  void DestroyActiveEngine();
  void ComputeDecayParameters(const Patch& settings);
  
  inline float ApplyModulations(
      float base_value,
      float modulation_amount,
      bool use_external_modulation,
      float external_modulation,
      bool use_internal_envelope,
      float envelope,
      float default_internal_modulation,
      float minimum_value,
      float maximum_value) {
    if (modulation_amount == 0.0f) {
      CONSTRAIN(base_value, minimum_value, maximum_value);
      return base_value;
    }
    float value = base_value;
    modulation_amount *= std::max(__builtin_fabsf(modulation_amount) - 0.05f, 0.05f);
    modulation_amount *= 1.05f;
    
    float modulation = use_external_modulation
        ? external_modulation
        : (use_internal_envelope ? envelope : default_internal_modulation);
    value += modulation_amount * modulation;
    CONSTRAIN(value, minimum_value, maximum_value);
    return value;
  }

  // The stock Voice keeps every engine alive (10.4 KiB) although only one
  // model is selected at a time. Keep the exact upstream engine classes and
  // swap them into a single union; this saves about 4.5 KiB per voice.
  union EngineStorage {
    EngineStorage() { }
    ~EngineStorage() { }
    VirtualAnalogEngine virtual_analog;
    WaveshapingEngine waveshaping;
    FMEngine fm;
    GrainEngine grain;
    AdditiveEngine additive;
    WavetableEngine wavetable;
    ChordEngine chord;
    SpeechEngine speech;
    SwarmEngine swarm;
    NoiseEngine noise;
    ParticleEngine particle;
    StringEngine string;
    BassDrumEngine bass_drum;
    SnareDrumEngine snare_drum;
    HiHatEngine hi_hat;
    VirtualAnalogVCFEngine virtual_analog_vcf;
    PhaseDistortionEngine phase_distortion;
    SixOpEngine six_op;
    WaveTerrainEngine wave_terrain;
    StringMachineEngine string_machine;
    ChiptuneEngine chiptune;
  } engine_storage_;
  Engine* active_engine_;
  stmlib::BufferAllocator* allocator_;

  stmlib::HysteresisQuantizer2 engine_quantizer_;
  
  bool reload_user_data_;
  /* Outputs the caller does not read (ENGINE_SKIP_*): requested for the next
   * Render, and used by the last one. They sit in existing padding. */
  uint8_t output_skip_;
  uint8_t rendered_output_skip_;
  int previous_engine_index_;
  float engine_cv_;
  
  float previous_note_;
  bool trigger_state_;
#if FM1_PLAITS_VOICE_LEVEL_CACHE
  uint32_t level_cache_key_;
  float level_cache_value_;
  bool level_cache_valid_;
#endif
#if FM1_PLAITS_VOICE_DECAY_CACHE
  uint32_t decay_cache_key_;
  size_t decay_cache_size_;
  float decay_cache_value_;
  bool decay_cache_valid_;
#endif
  
  DecayEnvelope decay_envelope_;
  LPGEnvelope lpg_envelope_;
  
  float trigger_delay_line_[kMaxTriggerDelay];
  DelayLine<float, kMaxTriggerDelay> trigger_delay_;
  
  ChannelPostProcessor out_post_processor_;
  ChannelPostProcessor aux_post_processor_;
  
#if FM1_PLAITS_DIRECT_OUTPUT
  // OUT and AUX share one array so a pointer into OUT can also index AUX.
  float raw_buffer_[2 * kRawFrames];

  /* What RenderDirect has prepared for the chunks of this engine. */
  enum DirectState {
    DIRECT_CHANGED = 0,   // prepare again
    DIRECT_GATED = 1,     // through the gate, which no longer moves
    DIRECT_ENVELOPED = 2  // the engine shapes its own level: no gate
  };
  void PrepareDirect(const PostProcessingSettings& settings, bool enveloped,
                     size_t size, uint8_t skip);
  void WriteDirect(int16_t* out, size_t position, size_t size, size_t end,
                   uint8_t unread, int32_t aux_mix);
  void LimitDirect(uint8_t outputs, size_t size);
  OutputGate output_gate_;
  float direct_gain_[2];      // raw OUT / AUX to 16-bit steps, before the gate
  float compressed_level_;
  uint8_t level_velocity_;
  uint8_t direct_state_;
  uint8_t limited_outputs_;   // ENGINE_SKIP_* bits of outputs with a limiter
  uint8_t silenced_outputs_;  // back in the mix, not yet rendered
  uint8_t trigger_history_;   // bit k: the trigger k chunks ago
  uint16_t raw_position_;      // the queued frames of the raw buffers
  uint16_t raw_end_;
  uint8_t held_chunks_;       // rendered with the present controls, up to 2
  bool chunk_enveloped_;
  bool chunk_moving_;         // a gate gain moves during the chunk
  bool chunk_twin_;           // the engine wrote the same signal to both
#else
  float out_buffer_[kMaxBlockSize];
  float aux_buffer_[kMaxBlockSize];
#endif
  
  DISALLOW_COPY_AND_ASSIGN(Voice);
};

}  // namespace plaits

#endif  // PLAITS_DSP_VOICE_H_
