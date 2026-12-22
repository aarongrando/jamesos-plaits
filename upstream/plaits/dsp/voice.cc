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

#include "../../../plaits_c_api.h"
#include "plaits/dsp/voice.h"

extern "C" void PLAITS_STATE_ABI_VOICE_SYMBOL(void) {}
#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void Voice::Init(BufferAllocator* allocator) {
  allocator_ = allocator;
  active_engine_ = NULL;
  static const float out_gain[kMaxEngines] = {
    1.0f, 0.7f, 1.0f, 1.0f, 1.0f, 0.7f, 0.8f, 0.5f,
    0.8f, 0.7f, 0.6f, 0.7f, 0.8f, 0.6f, 0.8f, -0.7f,
    -3.0f, -1.0f, -2.0f, -1.0f, -1.0f, 0.8f, 0.8f, 0.8f
  };
  static const float aux_gain[kMaxEngines] = {
    1.0f, 0.7f, 1.0f, 1.0f, 1.0f, 0.7f, 0.8f, 0.5f,
    0.8f, 0.6f, 0.6f, 0.6f, 0.8f, 0.6f, 0.8f, 0.8f,
    1.0f, -1.0f, 1.0f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f
  };
  static const bool already_enveloped[kMaxEngines] = {
    false, false, true, true, true, false, false, false,
    false, false, false, false, false, false, false, false,
    false, false, false, true, true, true, true, true
  };
  for (int i = 0; i < kMaxEngines; ++i) {
    model_post_processing_[i].out_gain = out_gain[i];
    model_post_processing_[i].aux_gain = aux_gain[i];
    model_post_processing_[i].already_enveloped = already_enveloped[i];
  }

  engine_quantizer_.Init(kMaxEngines, 0.05f, true);
  previous_engine_index_ = -1;
  reload_user_data_ = false;
  output_skip_ = 0;
  rendered_output_skip_ = 0;
  engine_cv_ = 0.0f;
  
  out_post_processor_.Init();
  aux_post_processor_.Init();

  decay_envelope_.Init();
  lpg_envelope_.Init();
  
  trigger_state_ = false;
  previous_note_ = 0.0f;
#if FM1_PLAITS_VOICE_LEVEL_CACHE
  level_cache_valid_ = false;
#endif
#if FM1_PLAITS_VOICE_DECAY_CACHE
  decay_cache_valid_ = false;
#endif
  
  trigger_delay_.Init(trigger_delay_line_);
#if FM1_PLAITS_DIRECT_OUTPUT
  output_gate_.Init();
  direct_gain_[0] = direct_gain_[1] = 0.0f;
  compressed_level_ = 0.0f;
  level_velocity_ = 0;
  direct_state_ = DIRECT_CHANGED;
  limited_outputs_ = 0;
  silenced_outputs_ = 0;
  trigger_history_ = 0;
  raw_position_ = raw_end_ = 0;
  chunk_enveloped_ = chunk_twin_ = chunk_moving_ = false;
#endif
}

PLAITS_COLD_INIT_ATTR void Voice::DestroyActiveEngine() {
  switch (previous_engine_index_) {
    case 0: engine_storage_.virtual_analog_vcf.~VirtualAnalogVCFEngine(); break;
    case 1: engine_storage_.phase_distortion.~PhaseDistortionEngine(); break;
    case 2: case 3: case 4: engine_storage_.six_op.~SixOpEngine(); break;
    case 5: engine_storage_.wave_terrain.~WaveTerrainEngine(); break;
    case 6: engine_storage_.string_machine.~StringMachineEngine(); break;
    case 7: engine_storage_.chiptune.~ChiptuneEngine(); break;
    case 8: engine_storage_.virtual_analog.~VirtualAnalogEngine(); break;
    case 9: engine_storage_.waveshaping.~WaveshapingEngine(); break;
    case 10: engine_storage_.fm.~FMEngine(); break;
    case 11: engine_storage_.grain.~GrainEngine(); break;
    case 12: engine_storage_.additive.~AdditiveEngine(); break;
    case 13: engine_storage_.wavetable.~WavetableEngine(); break;
    case 14: engine_storage_.chord.~ChordEngine(); break;
    case 15: engine_storage_.speech.~SpeechEngine(); break;
    case 16: engine_storage_.swarm.~SwarmEngine(); break;
    case 17: engine_storage_.noise.~NoiseEngine(); break;
    case 18: engine_storage_.particle.~ParticleEngine(); break;
    case 19: engine_storage_.string.~StringEngine(); break;
    case 20: engine_storage_.modal.~ModalEngine(); break;
    case 21: engine_storage_.bass_drum.~BassDrumEngine(); break;
    case 22: engine_storage_.snare_drum.~SnareDrumEngine(); break;
    case 23: engine_storage_.hi_hat.~HiHatEngine(); break;
    default: break;
  }
  active_engine_ = NULL;
}

PLAITS_COLD_INIT_ATTR Engine* Voice::ActivateEngine(int index) {
  DestroyActiveEngine();
  allocator_->Free();
  switch (index) {
    case 0: active_engine_ = ::new (&engine_storage_.virtual_analog_vcf) VirtualAnalogVCFEngine(); break;
    case 1: active_engine_ = ::new (&engine_storage_.phase_distortion) PhaseDistortionEngine(); break;
    case 2: case 3: case 4:
      active_engine_ = ::new (&engine_storage_.six_op) SixOpEngine(); break;
    case 5: active_engine_ = ::new (&engine_storage_.wave_terrain) WaveTerrainEngine(); break;
    case 6: active_engine_ = ::new (&engine_storage_.string_machine) StringMachineEngine(); break;
    case 7: active_engine_ = ::new (&engine_storage_.chiptune) ChiptuneEngine(); break;
    case 8: active_engine_ = ::new (&engine_storage_.virtual_analog) VirtualAnalogEngine(); break;
    case 9: active_engine_ = ::new (&engine_storage_.waveshaping) WaveshapingEngine(); break;
    case 10: active_engine_ = ::new (&engine_storage_.fm) FMEngine(); break;
    case 11: active_engine_ = ::new (&engine_storage_.grain) GrainEngine(); break;
    case 12: active_engine_ = ::new (&engine_storage_.additive) AdditiveEngine(); break;
    case 13: active_engine_ = ::new (&engine_storage_.wavetable) WavetableEngine(); break;
    case 14: active_engine_ = ::new (&engine_storage_.chord) ChordEngine(); break;
    case 15: active_engine_ = ::new (&engine_storage_.speech) SpeechEngine(); break;
    case 16: active_engine_ = ::new (&engine_storage_.swarm) SwarmEngine(); break;
    case 17: active_engine_ = ::new (&engine_storage_.noise) NoiseEngine(); break;
    case 18: active_engine_ = ::new (&engine_storage_.particle) ParticleEngine(); break;
    case 19: active_engine_ = ::new (&engine_storage_.string) StringEngine(); break;
    case 20: active_engine_ = ::new (&engine_storage_.modal) ModalEngine(); break;
    case 21: active_engine_ = ::new (&engine_storage_.bass_drum) BassDrumEngine(); break;
    case 22: active_engine_ = ::new (&engine_storage_.snare_drum) SnareDrumEngine(); break;
    default: active_engine_ = ::new (&engine_storage_.hi_hat) HiHatEngine(); break;
  }
  active_engine_->Init(allocator_);
  const uint8_t* data = NULL;
  if (index >= 2 && index <= 4) data = fm_patches_table[index - 2];
  active_engine_->LoadUserData(data);
  active_engine_->Reset();
  active_engine_->post_processing_settings = model_post_processing_[index];
#if FM1_PLAITS_DIRECT_OUTPUT
  // The trigger is patched and TIMBRE has no modulation: the chiptune engine
  // runs its own envelope with shape 0 for as long as it is selected.
  if (index == 7) engine_storage_.chiptune.set_envelope_shape(0.0f);
  direct_state_ = DIRECT_CHANGED;
  limited_outputs_ =
      (model_post_processing_[index].out_gain < 0.0f ? ENGINE_SKIP_OUT : 0) |
      (model_post_processing_[index].aux_gain < 0.0f ? ENGINE_SKIP_AUX : 0);
#endif
  return active_engine_;
}

void Voice::PrepareEngine(int index) {
  if (index < 0 || index >= kMaxEngines) return;
  const int engine_index = engine_quantizer_.Process(index, engine_cv_);
  if (engine_index != previous_engine_index_ || reload_user_data_) {
    ActivateEngine(engine_index);
    out_post_processor_.Reset();
    previous_engine_index_ = engine_index;
    reload_user_data_ = false;
  }
}

void Voice::Render(
    const Patch& patch,
    const Modulations& modulations,
    Frame* frames,
    size_t size) {
  // Trigger, LPG, internal envelope.

  // Patching is fixed by the only caller in this firmware (plaits_config.h);
  // constants let the compiler drop the unreachable paths.
  const bool trigger_patched = true;
  const bool frequency_patched = false;
  const bool timbre_patched = false;
  const bool morph_patched = false;
  const bool level_patched = true;
#if FM1_PLAITS_CAPI_FIXED_PATCH
  const float frequency_modulation_amount = 0.0f;
  const float timbre_modulation_amount = 0.0f;
  const float morph_modulation_amount = 0.0f;
#else
  const float frequency_modulation_amount = patch.frequency_modulation_amount;
  const float timbre_modulation_amount = patch.timbre_modulation_amount;
  const float morph_modulation_amount = patch.morph_modulation_amount;
#endif
#if FM1_PLAITS_CAPI_FIXED_PATCH
  const float decay = 0.5f;
#else
  const float decay = patch.decay;
#endif

#if PLAITS_USE_RENDER_CHUNK24
  /* The control envelopes update once per Voice::Render call. In 24-frame
   * mode, preserve their time constants by scaling to the actual call size.
   * Unselected models still render 12 frames and retain the reference step. */
  const float control_step_frames = static_cast<float>(size);
#else
  /* Preserve the reference 12-frame control cadence for all existing callers
   * when the larger source render experiment is disabled. */
  const float control_step_frames = static_cast<float>(kBlockSize);
#endif

  // Delay trigger by 1ms to deal with sequencers or MIDI interfaces whose
  // CV out lags behind the GATE out.
  trigger_delay_.Write(modulations.trigger);
  float trigger_value;
#if PLAITS_USE_RENDER_CHUNK24
  if (size == kBlockSize) {
    trigger_value = trigger_delay_.Read(kTriggerDelay);
  } else {
    /* Read(1) is this call's own trigger, so the official 12-frame
     * Read(kTriggerDelay) lags by (kTriggerDelay - 1) calls of 12 frames.
     * Keep that lag in frames at any call size: 3.0 calls at 24 frames (the
     * value the former Modal-only "+1" produced; plain kTriggerDelay * 12 / 24
     * read 2.5 and fired one 24-frame call early). */
    const float trigger_delay_blocks = 1.0f +
        static_cast<float>((kTriggerDelay - 1) * kBlockSize) /
        control_step_frames;
    trigger_value = trigger_delay_.Read(trigger_delay_blocks);
  }
#else
  trigger_value = trigger_delay_.Read(kTriggerDelay);
#endif
  
  bool previous_trigger_state = trigger_state_;
  if (!previous_trigger_state) {
    if (trigger_value > 0.3f) {
      trigger_state_ = true;
      if (!level_patched) {
        lpg_envelope_.Trigger();
      }
      decay_envelope_.Trigger();
      engine_cv_ = modulations.engine;
    }
  } else {
    if (trigger_value < 0.1f) {
      trigger_state_ = false;
    }
  }
  if (!trigger_patched) {
    engine_cv_ = modulations.engine;
  }

  // Engine selection.
  int engine_index = engine_quantizer_.Process(
      patch.engine,
      engine_cv_);
  
  Engine* e = active_engine_;
  bool engine_started = false;
  
  if (engine_index != previous_engine_index_ || reload_user_data_) {
    e = ActivateEngine(engine_index);
    // A new engine renders both outputs in its first block, whatever the
    // caller reads: that block sets the frequencies and the phase relations
    // between its oscillators that a later suspend has to preserve.
    rendered_output_skip_ = 0;
    engine_started = true;

    out_post_processor_.Reset();
    previous_engine_index_ = engine_index;
    reload_user_data_ = false;
  }
  EngineParameters p;
  const uint8_t skip = engine_started ? 0 : output_skip_;
  p.skip = skip;
  p.resume = rendered_output_skip_ & ~skip;
  p.suspend = skip & ~rendered_output_skip_;
  rendered_output_skip_ = skip;
  if (p.resume & ENGINE_SKIP_OUT) out_post_processor_.Resume();
  if (p.resume & ENGINE_SKIP_AUX) aux_post_processor_.Resume();
  p.note_frequency = 0.0f;
  p.note_frequency_cached = false;

  bool rising_edge = trigger_state_ && !previous_trigger_state;
  float note = (modulations.note + previous_note_) * 0.5f;
  previous_note_ = modulations.note;
  const PostProcessingSettings& pp_s = e->post_processing_settings;

  if (trigger_patched) {
    p.trigger = (rising_edge ? TRIGGER_RISING_EDGE : TRIGGER_LOW) | \
      (trigger_state_ ? TRIGGER_HIGH : TRIGGER_LOW);
  } else {
    p.trigger = TRIGGER_UNPATCHED;
  }
  
#if FM1_PLAITS_VOICE_DECAY_CACHE
  uint32_t decay_bits;
  __builtin_memcpy(&decay_bits, &decay, sizeof(decay_bits));
  if (!decay_cache_valid_ || decay_cache_key_ != decay_bits ||
      decay_cache_size_ != size) {
    decay_cache_value_ = (200.0f * control_step_frames) / kSampleRate *
        SemitonesToRatio(-96.0f * decay);
    decay_cache_key_ = decay_bits;
    decay_cache_size_ = size;
    decay_cache_valid_ = true;
  }
  const float short_decay = decay_cache_value_;
#else
  const float short_decay = (200.0f * control_step_frames) / kSampleRate *
      SemitonesToRatio(-96.0f * decay);
#endif
  float decay_envelope_for_controls;
  float decay_envelope_squared_for_pitch;
#if PLAITS_USE_RENDER_CHUNK24
  const bool modal_two_step = FM1_MODAL20_RENDER_CHUNK24 &&
      size == kMaxBlockSize && engine_index == 20;
  if (modal_two_step) {
    /* Keep envelope state at the 12-frame cadence. Use midpoint control
     * values for timbre/morph and mean-square for pitch for this 24-frame
     * Modal render. */
    const float half_decay = (200.0f * kBlockSize) / kSampleRate *
        SemitonesToRatio(-96.0f * decay);
    const float half_step = half_decay * 2.0f;
    decay_envelope_.Process(half_step);
    const float first_half_value = decay_envelope_.value();
    decay_envelope_.Process(half_step);
    const float second_half_value = decay_envelope_.value();
    decay_envelope_for_controls =
        0.5f * (first_half_value + second_half_value);
    decay_envelope_squared_for_pitch = 0.5f *
        (first_half_value * first_half_value +
         second_half_value * second_half_value);
  } else {
    decay_envelope_.Process(short_decay * 2.0f);
    decay_envelope_for_controls = decay_envelope_.value();
    decay_envelope_squared_for_pitch =
        decay_envelope_for_controls * decay_envelope_for_controls;
  }
#else
  decay_envelope_.Process(short_decay * 2.0f);
  decay_envelope_for_controls = decay_envelope_.value();
  decay_envelope_squared_for_pitch =
      decay_envelope_for_controls * decay_envelope_for_controls;
#endif

  float compressed_level;
#if FM1_PLAITS_VOICE_LEVEL_CACHE
  uint32_t level_bits;
  __builtin_memcpy(&level_bits, &modulations.level, sizeof(level_bits));
  if (!level_cache_valid_ || level_cache_key_ != level_bits) {
    compressed_level = 1.3f * modulations.level / (0.3f + __builtin_fabsf(modulations.level));
    CONSTRAIN(compressed_level, 0.0f, 1.0f);
    level_cache_value_ = compressed_level;
    level_cache_key_ = level_bits;
    level_cache_valid_ = true;
  } else {
    compressed_level = level_cache_value_;
  }
#else
  compressed_level = 1.3f * modulations.level / (0.3f + __builtin_fabsf(modulations.level));
  CONSTRAIN(compressed_level, 0.0f, 1.0f);
#endif
  p.accent = level_patched ? compressed_level : 0.8f;

  bool use_internal_envelope = trigger_patched;

  // Actual synthesis parameters.
  
  p.harmonics = patch.harmonics + modulations.harmonics;
  CONSTRAIN(p.harmonics, 0.0f, 1.0f);

  float internal_envelope_amplitude = 1.0f;
  float internal_envelope_amplitude_timbre = 1.0f;
  if (engine_index == 15) {
    internal_envelope_amplitude = 2.0f - p.harmonics * 6.0f;
    CONSTRAIN(internal_envelope_amplitude, 0.0f, 1.0f);
    static_cast<SpeechEngine*>(e)->set_prosody_amount(
        !trigger_patched || frequency_patched ?
            0.0f : frequency_modulation_amount);
    static_cast<SpeechEngine*>(e)->set_speed( 
        !trigger_patched || morph_patched ?
            0.0f : morph_modulation_amount);
  } else if (engine_index == 7) {
    if (trigger_patched && !timbre_patched) {
      // Disable internal envelope on TIMBRE, and enable the envelope generator
      // built into the chiptune engine.
      internal_envelope_amplitude_timbre = 0.0f;
      static_cast<ChiptuneEngine*>(e)->set_envelope_shape(timbre_modulation_amount);
    } else {
      static_cast<ChiptuneEngine*>(e)->set_envelope_shape(ChiptuneEngine::NO_ENVELOPE);
    }
  }
  
  p.note = ApplyModulations(
      patch.note + note,
      frequency_modulation_amount,
      frequency_patched,
      modulations.frequency,
      use_internal_envelope,
      internal_envelope_amplitude * \
          decay_envelope_squared_for_pitch * 48.0f,
      1.0f,
      -119.0f,
      120.0f);

  p.timbre = ApplyModulations(
      patch.timbre,
      timbre_modulation_amount,
      timbre_patched,
      modulations.timbre,
      use_internal_envelope,
      internal_envelope_amplitude_timbre * decay_envelope_for_controls,
      0.0f,
      0.0f,
      1.0f);

  p.morph = ApplyModulations(
      patch.morph,
      morph_modulation_amount,
      morph_patched,
      modulations.morph,
      use_internal_envelope,
      internal_envelope_amplitude * decay_envelope_for_controls,
      0.0f,
      0.0f,
      1.0f);

  bool already_enveloped = pp_s.already_enveloped;
  e->Render(p, out_buffer_, aux_buffer_, size, &already_enveloped);
  
  bool lpg_bypass = already_enveloped || \
      (!level_patched && !trigger_patched);
  
  // Compute LPG parameters.
  if (!lpg_bypass) {
    const float hf = patch.lpg_colour;
    const float decay_tail = (20.0f * control_step_frames) / kSampleRate *
        SemitonesToRatio(-72.0f * decay + 12.0f * hf) - short_decay;
    
    if (level_patched) {
      lpg_envelope_.ProcessLP(compressed_level, short_decay, decay_tail, hf);
    } else {
      const float attack = NoteToFrequency(p.note) * control_step_frames * 2.0f;
      lpg_envelope_.ProcessPing(attack, short_decay, decay_tail, hf);
    }
  } else {
    lpg_envelope_.Init();
  }

  const bool lpg_filter_prepared = !lpg_bypass;
  if (lpg_filter_prepared) {
    const bool coefficients_changed = out_post_processor_.PrepareLpgCoefficients(
        lpg_envelope_.frequency());
    /* The two filters have identical coefficient keys but independent
     * histories. Copy only when the shared frequency changes. */
    if (coefficients_changed) {
      aux_post_processor_.CopyLpgCoefficientsFrom(out_post_processor_);
    }
  }
  
  if (!(skip & ENGINE_SKIP_OUT))
  out_post_processor_.Process(
      pp_s.out_gain,
      lpg_bypass,
      lpg_envelope_.gain(),
      lpg_envelope_.frequency(),
      lpg_envelope_.hf_bleed(),
      out_buffer_,
      &frames->out,
      size,
      2
      , lpg_filter_prepared
      );

#ifndef FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS
#define FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS 0
#endif
  if (skip & ENGINE_SKIP_AUX) return;
#if FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS
  // SixOpEngine writes the same float to both channels. With a positive
  // matching gain and bypassed LPG the postprocessors only convert samples;
  // neither limiter nor LPG state advances. Preserve their independent state
  // for later engine changes and retain both channels in the output FIFO.
  // Without OUT there is nothing to copy, and AUX is converted by itself.
  if (!(skip & ENGINE_SKIP_OUT) &&
      engine_index >= 2 && engine_index <= 4 && lpg_bypass &&
      pp_s.out_gain >= 0.0f && pp_s.out_gain == pp_s.aux_gain) {
    for (size_t i = 0; i < size; ++i) frames[i].aux = frames[i].out;
  } else
#endif
  aux_post_processor_.Process(
      pp_s.aux_gain,
      lpg_bypass,
      lpg_envelope_.gain(),
      lpg_envelope_.frequency(),
      lpg_envelope_.hf_bleed(),
      aux_buffer_,
      &frames->aux,
      size,
      2
      , lpg_filter_prepared
      );
}

#if FM1_PLAITS_DIRECT_OUTPUT

/* The parts of the voice that only move when a control does. Once the gate
 * envelope repeats its own value, no chunk of this engine and level needs
 * them again. */
__attribute__((noinline)) void Voice::PrepareDirect(
    const PostProcessingSettings& settings,
    bool enveloped,
    size_t size,
    uint8_t skip) {
  // A negative gain asks for the limiter, which leaves its own gain to us.
  const float out_gain = settings.out_gain < 0.0f
      ? -32767.0f : settings.out_gain * -32767.0f;
  const float aux_gain = settings.aux_gain < 0.0f
      ? -32767.0f : settings.aux_gain * -32767.0f;
  const float out_scale =
      settings.out_gain < 0.0f ? settings.out_gain * -0.8f : 1.0f;
  const float aux_scale =
      settings.aux_gain < 0.0f ? settings.aux_gain * -0.8f : 1.0f;
  chunk_enveloped_ = enveloped;
  chunk_moving_ = false;
  // The six-operator engine writes one signal to both outputs.
  chunk_twin_ = enveloped && previous_engine_index_ >= 2 &&
      previous_engine_index_ <= 4;
  if (enveloped) {
    lpg_envelope_.Init();
    direct_gain_[0] = out_gain * out_scale;
    direct_gain_[1] = aux_gain * aux_scale;
    direct_state_ = DIRECT_ENVELOPED;
    return;
  }
  // DECAY 0.5 and gate colour 0, the adapter's fixed patch.
  const float step = static_cast<float>(size) / kSampleRate;
  const float short_decay = 200.0f * step * SemitonesToRatio(-48.0f);
  const float decay_tail = 20.0f * step * SemitonesToRatio(-36.0f) -
      short_decay;
  const float previous = lpg_envelope_.gain();
  lpg_envelope_.ProcessLP(compressed_level_, short_decay, decay_tail, 0.0f);
  const float gain = lpg_envelope_.gain();
  output_gate_.set_frequency(lpg_envelope_.frequency());
  // An output that is not rendered keeps the gain it had.
  if (!(skip & ENGINE_SKIP_OUT)) {
    chunk_moving_ |= output_gate_.set_gain(0, out_gain * gain, out_scale);
  }
  if (!(skip & ENGINE_SKIP_AUX)) {
    chunk_moving_ |= output_gate_.set_gain(1, aux_gain * gain, aux_scale);
  }
  direct_state_ = gain != previous || chunk_moving_
      ? DIRECT_CHANGED : DIRECT_GATED;
}

__attribute__((noinline)) void Voice::LimitDirect(
    uint8_t outputs, size_t size) {
  const PostProcessingSettings& settings =
      active_engine_->post_processing_settings;
  if (outputs & ENGINE_SKIP_OUT) {
    out_post_processor_.Limit(-settings.out_gain, out_buffer_, size);
  }
  if (outputs & ENGINE_SKIP_AUX) {
    aux_post_processor_.Limit(-settings.aux_gain, aux_buffer_, size);
  }
}

namespace {

/* Raw frames of an engine with its own envelope, one output. `share` applies
 * the 32767/32768 of a mix that reads this signal at full weight. */
template<bool share>
__attribute__((noinline)) void WriteOne(const float* in, float gain,
                                        int16_t* out, size_t size) {
  auto next = [&]() __attribute__((always_inline)) {
    int32_t x = VoiceSample(*in++ * gain);
    if (share) x = (x * 32767) >> 15;
    *out++ = static_cast<int16_t>(x);
  };
  for (size_t i = size >> 2; i; --i) { next(); next(); next(); next(); }
  for (size &= 3; size; --size) next();
}

/* Both outputs. AUX is kRawFrames after OUT. */
__attribute__((noinline)) void WriteTwo(const float* in, const float* gains,
                                        int16_t* out, size_t size,
                                        int32_t aux_mix) {
  const float gain = gains[0];
  const float gain2 = gains[1];
  const int32_t out_mix = 32767 - aux_mix;
  auto next = [&]() __attribute__((always_inline)) {
    int32_t x = VoiceSample(*in * gain) * out_mix;
    x += VoiceSample(in[kRawFrames] * gain2) * aux_mix;
    ++in;
    *out++ = static_cast<int16_t>(x >> 15);
  };
  for (size_t i = size >> 2; i; --i) { next(); next(); next(); next(); }
  for (size &= 3; size; --size) next();
}

}  // namespace

/* `size` of the raw frames from `position` to `end`, gated and mixed. */
inline __attribute__((always_inline)) void Voice::WriteDirect(
    int16_t* out,
    size_t position,
    size_t size,
    size_t end,
    uint8_t unread,
    int32_t aux_mix) {
  static_assert(sizeof(out_buffer_) == kRawFrames * sizeof(float),
                "AUX follows OUT");
  const float* const in = &out_buffer_[position];
  const int only = unread & ENGINE_SKIP_OUT ? 1 : 0;
  if (!chunk_enveloped_) {
    if (__builtin_expect(chunk_moving_, 0)) {
      const size_t left = end - position;
      if (!only) output_gate_.Moving(0, in, out, size, left, false, 0);
      if (!(unread & ENGINE_SKIP_AUX)) {
        output_gate_.Moving(1, in + kRawFrames, out, size, left, !only,
                            aux_mix);
      }
    } else if (!unread) {
      output_gate_.Two(in, out, size, aux_mix);
      return;
    } else {
      output_gate_.One(only, in + (only ? kRawFrames : 0), out, size);
    }
    if (only) {
      for (size_t i = 0; i < size; ++i) out[i] = (out[i] * 32767) >> 15;
    }
  } else if (unread & ENGINE_SKIP_AUX) {
    WriteOne<false>(in, direct_gain_[0], out, size);
  } else if (only | chunk_twin_) {
    WriteOne<true>(in + (only ? kRawFrames : 0), direct_gain_[only], out,
                   size);
  } else {
    WriteTwo(in, direct_gain_, out, size, aux_mix);
  }
}

uint32_t Voice::RenderDirect(
    const DirectRequest& request,
    int16_t* out,
    size_t n) {
  const uint8_t unread = !request.aux_mix ? ENGINE_SKIP_AUX
      : request.aux_mix >= 32767u ? ENGINE_SKIP_OUT : 0;
  const int32_t aux_mix = request.aux_mix < 32767u ? request.aux_mix : 32767;

  // An output that comes back into the mix. The queued frames hold nothing
  // for it, so they are given silence there, or the other side in the
  // six-operator banks, which play one signal on both. Its gate starts at rest.
  const uint8_t returning =
      rendered_output_skip_ & ~(unread | silenced_outputs_);
  if (__builtin_expect(returning, 0)) {
    const bool out_returns = returning & ENGINE_SKIP_OUT;  // Never both.
    float* const buffer = out_returns ? out_buffer_ : aux_buffer_;
    const float* const other = out_returns ? aux_buffer_ : out_buffer_;
    for (size_t i = raw_position_; i < raw_end_; ++i) {
      buffer[i] = chunk_twin_ ? other[i] : 0.0f;
    }
    output_gate_.Rest(returning & ENGINE_SKIP_OUT ? 0 : 1);
    silenced_outputs_ |= returning;
    direct_state_ = DIRECT_CHANGED;
  }

  EngineParameters p;
  const size_t size = request.chunk;
  // The reference lag of kTriggerDelay - 1 chunks of kBlockSize frames.
  const uint32_t lag = size == kBlockSize
      ? kTriggerDelay - 1 : (kTriggerDelay - 1) * kBlockSize / size;
  const uint32_t gate = request.gate ? 1 : 0;
  uint32_t trigger = request.low_first ? 0 : gate;
  uint32_t chunks = 0;
  // The first pass writes the frames left from the last request.
  size_t position = raw_position_;
  size_t end = raw_end_;
  for (;;) {
    if (end != position) {
      const size_t count = end - position < n ? end - position : n;
      WriteDirect(out, position, count, end, unread, aux_mix);
      out += count;
      n -= count;
      position += count;
    }
    if (!n) {
      raw_position_ = position;
      raw_end_ = end;
      return chunks;
    }

    // Whether the outputs the engine renders change after this chunk.
    bool outputs_change = false;
    if (!chunks) {
      if (__builtin_expect(request.velocity != level_velocity_, 0)) {
        const float level =
            static_cast<float>(request.velocity) * (1.0f / 127.0f);
        level_velocity_ = request.velocity;
        compressed_level_ = 1.3f * level / (0.3f + level);
        CONSTRAIN(compressed_level_, 0.0f, 1.0f);
        direct_state_ = DIRECT_CHANGED;
      }
      p.note = request.note;
      CONSTRAIN(p.note, -119.0f, 120.0f);
      p.harmonics = request.harmonics;
      CONSTRAIN(p.harmonics, 0.0f, 1.0f);
      p.timbre = request.timbre;
      CONSTRAIN(p.timbre, 0.0f, 1.0f);
      p.morph = request.morph;
      CONSTRAIN(p.morph, 0.0f, 1.0f);
      p.accent = compressed_level_;
      p.note_frequency = 0.0f;
      p.note_frequency_cached = false;
      if (__builtin_expect(request.engine != previous_engine_index_ ||
                           reload_user_data_, 0)) {
        ActivateEngine(request.engine);
        out_post_processor_.Reset();
        previous_engine_index_ = request.engine;
        reload_user_data_ = false;
        // A new engine renders both outputs in its first block, whatever the
        // caller reads (see Render).
        rendered_output_skip_ = 0;
        p.skip = p.resume = p.suspend = 0;
        outputs_change = unread != 0;
      } else {
        p.skip = unread;
        p.resume = rendered_output_skip_ & ~unread;
        p.suspend = unread & ~rendered_output_skip_;
        rendered_output_skip_ = unread;
        outputs_change = (p.resume | p.suspend) != 0;
      }
      silenced_outputs_ = 0;
    } else if (rendered_output_skip_ != unread) {
      p.skip = p.suspend = rendered_output_skip_ = unread;
      outputs_change = true;
    } else {
      p.resume = p.suspend = 0;
    }

    // Render what is still wanted, as far as the frames share one gate
    // setting and the raw buffers hold them. Only the speech engine can
    // switch between its own envelope and the gate, in the first chunk that
    // has new controls.
    const bool together = !outputs_change && (request.engine != 15 || chunks);
    const uint32_t trigger_window = (2u << lag) - 1u;
    Engine* const e = active_engine_;
    uint32_t history = trigger_history_;
    bool high = trigger_state_;
    bool again;
    position = end = 0;
    do {
      history = (history << 1) | trigger;
      trigger = gate;
      const bool was_high = high;
      high = (history >> lag) & 1u;
      p.trigger = !high ? TRIGGER_LOW
          : was_high ? TRIGGER_HIGH : TRIGGER_RISING_EDGE | TRIGGER_HIGH;

      bool enveloped = e->post_processing_settings.already_enveloped;
      size_t run = size;
      if (e->steady && !outputs_change && chunks > 1 && was_high == high &&
          direct_state_ != DIRECT_CHANGED &&
          ((history & trigger_window) == 0 ||
           (history & trigger_window) == trigger_window)) {
        const size_t wanted = n - end;
        const size_t space =
            kMaxRunSize < kRawFrames - end ? kMaxRunSize : kRawFrames - end;
        // The last short call would render the frames up to a full chunk.
        run = (wanted + kBlockSize - 1) / kBlockSize * kBlockSize;
        if (run > space) run = space;
      }
      p.in_blocks = run != size;
      e->Render(p, &out_buffer_[end], &aux_buffer_[end], run, &enveloped);
      ++chunks;
      end += run;
      again = together && end < n && end + size <= kRawFrames;
      if (__builtin_expect(
              direct_state_ != (enveloped ? DIRECT_ENVELOPED : DIRECT_GATED),
              0)) {
        PrepareDirect(e->post_processing_settings, enveloped, size, p.skip);
        if (unread && !p.skip) {
          output_gate_.Settle(unread & ENGINE_SKIP_OUT ? 0 : 1);
        }
        again = again && direct_state_ != DIRECT_CHANGED;
      }
    } while (again);
    const uint8_t limited = limited_outputs_ & ~p.skip;
    if (limited) LimitDirect(limited, end);
    trigger_history_ = history;
    trigger_state_ = high;
  }
}
#endif  // FM1_PLAITS_DIRECT_OUTPUT

}  // namespace plaits
