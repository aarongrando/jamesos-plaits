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

// Only the active engine needs a mutable copy of its settings.
static const PostProcessingSettings kModelPostProcessing[kMaxEngines] = {
  {1.0f, 1.0f, false}, {0.7f, 0.7f, false},
  {1.0f, 1.0f, true}, {1.0f, 1.0f, true},
  {1.0f, 1.0f, true}, {0.7f, 0.7f, false},
  {0.8f, 0.8f, false}, {0.5f, 0.5f, false},
  {0.8f, 0.8f, false}, {0.7f, 0.6f, false},
  {0.6f, 0.6f, false}, {0.7f, 0.6f, false},
  {0.8f, 0.8f, false}, {0.6f, 0.6f, false},
  {0.8f, 0.8f, false}, {-0.7f, 0.8f, false},
  {-3.0f, 1.0f, false}, {-1.0f, -1.0f, false},
  {-2.0f, 1.0f, false}, {-1.0f, 0.8f, true},
  {-1.0f, 0.8f, true}, {0.8f, 0.8f, true},
  {0.8f, 0.8f, true}, {0.8f, 0.8f, true},
};

PLAITS_COLD_INIT_ATTR void Voice::Init(BufferAllocator* allocator) {
  allocator_ = allocator;
  visited_engines_ = 0;
  active_engine_ = NULL;
  engine_quantizer_.Init(kMaxEngines, 0.05f, true);
  previous_engine_index_ = -1;
  reload_user_data_ = false;
  has_rendered_ = false;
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
  held_chunks_ = 0;
  limited_outputs_ = 0;
  trigger_history_ = 0;
  raw_position_ = raw_end_ = 0;
  raw_buffer_ = short_buffer_;
  raw_capacity_ = kMaxBlockSize;
  chunk_enveloped_ = chunk_twin_ = chunk_moving_ = false;
#endif
}

namespace {

template<typename T>
void Save(Engine* engine, typename T::SavedState* state) {
  T* current = static_cast<T*>(engine);
  current->SaveState(state);
  current->~T();
}

template<typename T>
T* Start(BufferAllocator* allocator) {
  T* storage = allocator->Allocate<T>();
  // The previous model may have used these bytes for delay samples.
  __builtin_memset(static_cast<void*>(storage), 0, sizeof(T));
  T* engine = ::new (storage) T();
  engine->Init(allocator);
  return engine;
}

template<>
SixOpEngine* Start<SixOpEngine>(BufferAllocator* allocator) {
  auto* engine = ::new (allocator->Allocate<SixOpEngine>()) SixOpEngine();
  engine->InitForVoice(allocator);
  return engine;
}

template<typename T>
T* Start(BufferAllocator* allocator, bool returning,
         const typename T::SavedState& state) {
  T* engine = Start<T>(allocator);
  if (returning) engine->RestoreState(state);
  return engine;
}

}  // namespace

PLAITS_COLD_INIT_ATTR void Voice::SaveActiveEngine() {
  auto& s = engine_storage_;
  switch (previous_engine_index_) {
    case 2: case 3: case 4: Save<SixOpEngine>(active_engine_, &s.six_op); break;
    case 12: Save<AdditiveEngine>(active_engine_, &s.additive); break;
    case 16: static_cast<SwarmEngine*>(active_engine_)->~SwarmEngine(); break;
    case 19: Save<StringEngine>(active_engine_, &s.string); break;
    case 20: Save<ModalEngine>(active_engine_, &s.modal); break;
    case 21: Save<BassDrumEngine>(active_engine_, &s.bass_drum); break;
    case 22: Save<SnareDrumEngine>(active_engine_, &s.snare_drum); break;
    case 23: Save<HiHatEngine>(active_engine_, &s.hi_hat); break;
  }
}

PLAITS_COLD_INIT_ATTR void Voice::ConstructEngine(int index) {
  SaveActiveEngine();
  allocator_->Free();
#if FM1_PLAITS_DIRECT_OUTPUT
  // String uses four-block interpolation. Limit Snare to its hold buffer.
  // Speech shares the remaining space with the decoded words.
  raw_capacity_ = index == 15 ? kSpeechRunSize
      : index == 18 ? kMaxBlockSize
      : index == 19 ? kStringRunSize
      : index == 22 ? 11 * kBlockSize : kMaxRunSize;
  raw_buffer_ = index == 18 ? short_buffer_
      : allocator_->Allocate<float>(2 * raw_capacity_);
#endif
  const uint32_t bit = 1u << (index >= 2 && index <= 4 ? 2 : index);
  const bool returning = (visited_engines_ & bit) != 0;
  visited_engines_ |= bit;
  auto& s = engine_storage_;
  switch (index) {
    case 0: active_engine_ = &s.virtual_analog_vcf; break;
    case 1: active_engine_ = &s.phase_distortion; break;
    case 2: case 3: case 4:
      active_engine_ = Start<SixOpEngine>(allocator_, returning, s.six_op);
      return;
    case 5: active_engine_ = &s.wave_terrain; break;
    case 6: active_engine_ = &s.string_machine; break;
    case 7: active_engine_ = &s.chiptune; break;
    case 8: active_engine_ = &s.virtual_analog; break;
    case 9: active_engine_ = &s.waveshaping; break;
    case 10: active_engine_ = &s.fm; break;
    case 11: active_engine_ = &s.grain; break;
    case 12:
      active_engine_ = Start<AdditiveEngine>(allocator_, returning, s.additive);
      return;
    case 13: active_engine_ = &s.wavetable; break;
    case 14: active_engine_ = &s.chord; break;
    case 15: active_engine_ = &s.speech; break;
    case 16:
      // Reset builds every swarm oscillator afresh.
      active_engine_ = Start<SwarmEngine>(allocator_);
      return;
    case 17: active_engine_ = &s.noise; break;
    case 18: active_engine_ = &s.particle; break;
    case 19:
      active_engine_ = Start<StringEngine>(allocator_, returning, s.string);
      return;
    case 20:
      active_engine_ = Start<ModalEngine>(allocator_, returning, s.modal);
      return;
    case 21:
      active_engine_ = Start<BassDrumEngine>(allocator_, returning, s.bass_drum);
      return;
    case 22:
      active_engine_ = Start<SnareDrumEngine>(allocator_, returning, s.snare_drum);
      return;
    case 23:
      active_engine_ = Start<HiHatEngine>(allocator_, returning, s.hi_hat);
      return;
  }
  // Resident engines reuse the same scratch addresses on every visit.
  // LoadUserData and Reset rebuild their contents, just as in Plaits.
  if (!returning) active_engine_->Init(allocator_);
}

PLAITS_COLD_INIT_ATTR Engine* Voice::ActivateEngine(int index) {
  // Plaits registers the same engine for all three FM banks. Loading a
  // new bank keeps both operator sets, LFOs and the queued half-block.
  const bool fm = index >= 2 && index <= 4;
  if (!fm || previous_engine_index_ < 2 || previous_engine_index_ > 4) {
    ConstructEngine(index);
  }
  active_engine_->LoadUserData(fm ? fm_patches_table[index - 2] : nullptr);
  active_engine_->Reset();
  active_engine_->post_processing_settings = kModelPostProcessing[index];
#if FM1_PLAITS_DIRECT_OUTPUT
  // The trigger is patched and TIMBRE has no modulation: the chiptune engine
  // runs its own envelope with shape 0 for as long as it is selected.
  if (index == 7) engine_storage_.chiptune.set_envelope_shape(0.0f);
  direct_state_ = DIRECT_CHANGED;
  held_chunks_ = 0;
  limited_outputs_ =
      (kModelPostProcessing[index].out_gain < 0.0f ? ENGINE_SKIP_OUT : 0) |
      (kModelPostProcessing[index].aux_gain < 0.0f ? ENGINE_SKIP_AUX : 0);
#endif
  return active_engine_;
}

void Voice::PrepareEngine(int index) {
  // Reusing the arena would erase a playing model's delay lines even if
  // the next render never selects the proposed model. Only prewarm cold
  // voices. A live switch takes place after the queued frames are read.
  if (has_rendered_ || index < 0 || index >= kMaxEngines) return;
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
  has_rendered_ = true;
#if FM1_PLAITS_DIRECT_OUTPUT
  float* const out_buffer_ = short_buffer_;
  float* const aux_buffer_ = short_buffer_ + kMaxBlockSize;
#else
  float out_buffer_[kMaxBlockSize], aux_buffer_[kMaxBlockSize];
#endif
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
  
  if (engine_index != previous_engine_index_ || reload_user_data_) {
    ActivateEngine(engine_index);
    out_post_processor_.Reset();
    previous_engine_index_ = engine_index;
    reload_user_data_ = false;
  }
  Engine* const e = active_engine_;
  EngineParameters p = {};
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
#if FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS
  // SixOpEngine writes the same float to both channels. With a positive
  // matching gain and bypassed LPG the postprocessors only convert samples;
  // neither limiter nor LPG state advances. Preserve their independent state
  // for later engine changes and retain both channels in the output FIFO.
  if (engine_index >= 2 && engine_index <= 4 && lpg_bypass &&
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
    size_t size) {
  // A negative gain asks for the limiter, followed by unity gain.
  const float out_gain = settings.out_gain < 0.0f
      ? -32767.0f : settings.out_gain * -32767.0f;
  const float aux_gain = settings.aux_gain < 0.0f
      ? -32767.0f : settings.aux_gain * -32767.0f;
  chunk_enveloped_ = enveloped;
  chunk_moving_ = false;
  // The six-operator engine writes one signal to both outputs.
  chunk_twin_ = enveloped && previous_engine_index_ >= 2 &&
      previous_engine_index_ <= 4;
  if (enveloped) {
    lpg_envelope_.Init();
    direct_gain_[0] = out_gain;
    direct_gain_[1] = aux_gain;
    direct_state_ = DIRECT_ENVELOPED;
    return;
  }
  // DECAY 0.5 and gate colour 0, the adapter's fixed patch.
  const float frames = static_cast<float>(size);
  const float short_decay =
      (200.0f * frames) / kSampleRate * SemitonesToRatio(-48.0f);
  const float decay_tail =
      (20.0f * frames) / kSampleRate * SemitonesToRatio(-36.0f) - short_decay;
  const float previous = lpg_envelope_.gain();
  lpg_envelope_.ProcessLP(compressed_level_, short_decay, decay_tail, 0.0f);
  const float gain = lpg_envelope_.gain();
  output_gate_.set_frequency(lpg_envelope_.frequency());
  chunk_moving_ = output_gate_.set_gain(0, out_gain * gain, size);
  chunk_moving_ |= output_gate_.set_gain(1, aux_gain * gain, size);
  direct_state_ = gain != previous || chunk_moving_
      ? DIRECT_CHANGED : DIRECT_GATED;
}

inline __attribute__((always_inline)) void Voice::LimitDirect(
    uint8_t outputs, size_t size) {
  const PostProcessingSettings& settings =
      active_engine_->post_processing_settings;
  if (outputs & ENGINE_SKIP_OUT) {
    out_post_processor_.Limit(-settings.out_gain, raw_buffer_, size);
  }
  if (outputs & ENGINE_SKIP_AUX) {
    aux_post_processor_.Limit(-settings.aux_gain, raw_buffer_ + raw_capacity_, size);
  }
}

namespace {

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// For an already enveloped voice, overlap each conversion with the
// next load and each store with the next multiply. Both source registers
// in a packet are read before either result is written. Enter at the
// remainder and finish the last frame without fetching past the input.
#define PLAITS_WRITE_GROUP(frame) \
    "if (r7 == 0) goto .Lwrite8%=\n" \
    "if (r7 == 4) goto .Lwrite4%=\n" \
    "if (r7 == 1) goto .Lwrite1%=\n" \
    "if (r7 == 2) goto .Lwrite2%=\n" \
    "if (r7 == 3) goto .Lwrite3%=\n" \
    "if (r7 == 5) goto .Lwrite5%=\n" \
    "if (r7 == 6) goto .Lwrite6%=\n" \
    "goto .Lwrite7%=\n" \
    ".LwriteNext%=:\n" frame \
    ".Lwrite8%=:\n" frame \
    ".Lwrite7%=:\n" frame \
    ".Lwrite6%=:\n" frame \
    ".Lwrite5%=:\n" frame \
    ".Lwrite4%=:\n" frame \
    ".Lwrite3%=:\n" frame \
    ".Lwrite2%=:\n" frame \
    ".Lwrite1%=:\n" \
    "if (--%[n] != 0) goto .LwriteNext%=\n"

#define PLAITS_WRITE_LOAD " #\nr4 = [%[in]++=4]"
#define PLAITS_WRITE_STORE "h[%[out]++=2] = r6\n"

// share applies exactly the Q15 mix weight of 32767 to a single signal.
template<bool share>
__attribute__((noinline)) void WriteOne(
    const float* in, float gain, int16_t* out, size_t size) {
  if (!size) return;
#define PLAITS_WRITE_CLIP(fetch) \
    "r6 = ftoi(r6) (trunc)" fetch "\n" \
    "r6 = r6 + 1\n" \
    "r6 = sat16(r6) (s)\n" \
    ".if %c[share]\n" \
    "r6 = r6.l * %[scale].l (ssat)\n" \
    "r6 = r6 >> 15\n" \
    ".endif\n"
#define PLAITS_WRITE_SINGLE \
    PLAITS_WRITE_CLIP(PLAITS_WRITE_LOAD) \
    "r6 = r4 * %[gain] (f) #\n" PLAITS_WRITE_STORE
  __asm__ volatile(
      "r7 = %[n] & 7" PLAITS_WRITE_LOAD "\n"
      "%[n] = %[n] + 7\n"
      "%[n] = %[n] >> 3\n"
      "r6 = r4 * %[gain] (f)\n"
      PLAITS_WRITE_GROUP(PLAITS_WRITE_SINGLE)
      PLAITS_WRITE_CLIP("") PLAITS_WRITE_STORE
      : [in] "+&w"(in), [n] "+&r"(size), [out] "+&w"(out)
      : [gain] "r"(gain), [share] "i"(share), [scale] "r"(32767)
      : "r4", "r6", "r7", "cc", "memory");
#undef PLAITS_WRITE_CLIP
#undef PLAITS_WRITE_SINGLE
}

__attribute__((noinline)) void WriteTwo(
    const float* in, const float* aux, const float* gains,
    int16_t* out, size_t size, int32_t aux_mix) {
  if (!size) return;
  // Saturate each channel separately, then mix the two signed integers.
  // Both clipped samples and both Q15 weights fit signed halves. With
  // complementary weights the 32-bit sum never reaches saturation.
#define PLAITS_WRITE_MIX(x, y) \
    "r6 = ftoi(r6) (trunc)" x "\n" \
    "r7 = ftoi(r5) (trunc)" y "\n" \
    "r6 = r6 + 1\n" \
    "r7 = r7 + 1\n" \
    "r6 = sat16(r6) (s)\n" \
    "r7 = sat16(r7) (s)\n" \
    "r6 = r6.l * %[weight].l (ssat)\n" \
    "r6 += r7.l * %[mix].l (ssat)\n" \
    "r6 = r6 >> 15\n"
#define PLAITS_WRITE_BOTH \
    PLAITS_WRITE_MIX(PLAITS_WRITE_LOAD, " #\nr5 = [%[aux]++=4]") \
    "r6 = r4 * %[gain] (f) #\n" PLAITS_WRITE_STORE \
    "r5 = r5 * %[gain2] (f)\n"
  __asm__ volatile(
      "r7 = %[n] & 7" PLAITS_WRITE_LOAD "\n"
      "%[n] = %[n] + 7 #\nr5 = [%[aux]++=4]\n"
      "%[n] = %[n] >> 3\n"
      "r6 = r4 * %[gain] (f)\n"
      "r5 = r5 * %[gain2] (f)\n"
      PLAITS_WRITE_GROUP(PLAITS_WRITE_BOTH)
      PLAITS_WRITE_MIX("", "") PLAITS_WRITE_STORE
      : [in] "+&w"(in), [n] "+&r"(size), [out] "+&w"(out), [aux] "+&w"(aux)
      : [gain] "r"(gains[0]), [gain2] "r"(gains[1]),
        [weight] "r"(32767 - aux_mix), [mix] "r"(aux_mix)
      : "r4", "r5", "r6", "r7", "cc", "memory");
#undef PLAITS_WRITE_MIX
#undef PLAITS_WRITE_BOTH
}
#undef PLAITS_WRITE_GROUP
#undef PLAITS_WRITE_LOAD
#undef PLAITS_WRITE_STORE
#else
// Keep four independent conversions in flight before storing their results.
// This gives the R3 scheduler loads to pair with arithmetic and saturation.
template<typename Sample>
inline __attribute__((always_inline)) void WriteFour(
    int16_t* out, const Sample& sample) {
  int16_t values[4];
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
  for (int i = 0; i < 4; ++i) values[i] = sample(i);
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
  for (int i = 0; i < 4; ++i) out[i] = values[i];
}

/* Raw frames of an engine with its own envelope, one output. `share` applies
 * the 32767/32768 of a mix that reads this signal at full weight. */
template<bool share>
__attribute__((noinline)) void WriteOne(
    const float* in, float gain, int16_t* out, size_t size) {
  auto sample = [&](size_t i) __attribute__((always_inline)) {
    int32_t x = VoiceSample(in[i] * gain);
    return share ? (x * 32767) >> 15 : x;
  };
  for (size_t left = size / 4; left; --left) {
    WriteFour(out, sample);
    in += 4;
    out += 4;
  }
  for (size_t i = 0; i < size % 4; ++i) out[i] = sample(i);
}

/* Both outputs, with independent clipping before mixing. */
__attribute__((noinline)) void WriteTwo(
    const float* in, const float* aux, const float* gains,
    int16_t* out, size_t size, int32_t aux_mix) {
  const float gain = gains[0];
  const float gain2 = gains[1];
  const int32_t out_mix = 32767 - aux_mix;
  auto sample = [&](size_t i) __attribute__((always_inline)) {
    int32_t x = VoiceSample(in[i] * gain) * out_mix;
    x += VoiceSample(aux[i] * gain2) * aux_mix;
    return x >> 15;
  };
  for (size_t left = size / 4; left; --left) {
    WriteFour(out, sample);
    in += 4;
    aux += 4;
    out += 4;
  }
  for (size_t i = 0; i < size % 4; ++i) out[i] = sample(i);
}
#endif

// Keep the full delay even when a 24-frame engine reads a shorter history.
// Once these bits all match the gate, shifting in more copies changes none.
inline __attribute__((always_inline)) bool TriggerRests(
    uint32_t history, uint32_t gate) {
  static_assert(kTriggerDelay <= 8, "trigger history must fit in a byte");
  return ((history + gate) & ((1u << kTriggerDelay) - 1u)) == 0;
}

}  // namespace

/* Gate and mix the requested portion of the raw frames. */
inline __attribute__((always_inline)) void Voice::WriteDirect(
    int16_t* out,
    size_t position,
    size_t size,
    int32_t aux_mix) {
  const float* const in = raw_buffer_ + position;
  const float* const aux = in + raw_capacity_;
  if (!chunk_enveloped_) {
    if (__builtin_expect(chunk_moving_, 0)) {
      output_gate_.Process<true>(in, aux, out, size, aux_mix);
    } else if (!aux_mix) {
      output_gate_.Process<false, true>(in, aux, out, size, 0);
    } else {
      output_gate_.Process<false>(in, aux, out, size, aux_mix);
    }
  } else if (!aux_mix) {
    WriteOne<false>(in, direct_gain_[0], out, size);
  } else if (chunk_twin_ || aux_mix == 32767) {
    const int channel = aux_mix == 32767;
    WriteOne<true>(channel ? aux : in, direct_gain_[channel], out, size);
  } else {
    WriteTwo(in, aux, direct_gain_, out, size, aux_mix);
  }
}

// The delay line occupies the whole arena in Particles. Consume complete
// runs here while the persistent queue is empty. The ordinary path keeps
// both channels of any partial last block for the next request.
static constexpr size_t kParticleRun = 4 * kBlockSize;
__attribute__((noinline)) void Voice::RenderParticleRun(
    const EngineParameters& p, int16_t* out, int32_t aux_mix) {
  static_assert(kParticleRun <= sizeof(short_buffer_) / sizeof(float),
                "the main output must fit in the empty queue");
  float* const main = short_buffer_;
  float aux[kParticleRun];
  bool enveloped = false;
  auto& engine = engine_storage_.particle;
  engine.ParticleEngine::Render(p, main, aux, kParticleRun, &enveloped);
  out_post_processor_.Limit(
      -engine.post_processing_settings.out_gain, main, kParticleRun);
  output_gate_.Process<false>(main, aux, out, kParticleRun, aux_mix);
}

uint32_t Voice::RenderDirect(
    const DirectRequest& request,
    int16_t* out,
    size_t n) {
  const int32_t aux_mix = request.aux_mix < 32767u ? request.aux_mix : 32767;

  // OSC MIX can change between requests, even in the middle of a queued
  // block. Advance both signal paths continuously and mix only on readout.
  EngineParameters p;
  // Chiptune has its own envelope, and no limiter on AUX. If the
  // current call consumes only OUT we still keep the full last block:
  // a subsequent request may mix in the remaining AUX frames.
  p.skip = !aux_mix && request.engine == 7 ? ENGINE_AUX_TAIL : 0;
  p.resume = p.suspend = 0;
  const size_t size = request.chunk;
  const uint32_t gate = request.gate ? 1 : 0;
  // Preserve the reference lag of kTriggerDelay - 1 twelve-frame chunks.
  const uint32_t lag = size == kBlockSize
      ? kTriggerDelay - 1 : (kTriggerDelay - 1) / 2;
  uint32_t trigger = request.low_first ? 0 : gate;
  uint32_t history = trigger_history_;
  uint32_t chunks = 0;
  uint32_t held = 0;  // 2 once controls allow a run
  // The trigger, the outputs and the output stage repeat the last chunk.
  bool settled = false;
  // The first pass writes the frames left from the last request.
  size_t position = raw_position_;
  size_t end = raw_end_;
  for (;;) {
    if (end != position) {
      const size_t count = end - position < n ? end - position : n;
      WriteDirect(out, position, count, aux_mix);
      out += count;
      n -= count;
      position += count;
    }
    if (!n) break;

    if (!chunks) {
      has_rendered_ = true;
      // String is sensitive to grouping after a retrigger. Keep its two
      // short calls at each request boundary.
      held = request.held && request.engine != 19 ? held_chunks_ : 0;
      if (__builtin_expect(request.velocity != level_velocity_, 0)) {
        const float level =
            static_cast<float>(request.velocity) * (1.0f / 127.0f);
        level_velocity_ = request.velocity;
        compressed_level_ = 1.3f * level / (0.3f + level);
        CONSTRAIN(compressed_level_, 0.0f, 1.0f);
        direct_state_ = DIRECT_CHANGED;
        held = 0;
      }
      p.note = FiniteClamp(request.note, -119.0f, 120.0f);
      p.harmonics = FiniteClamp(request.harmonics, 0.0f, 1.0f);
      p.timbre = FiniteClamp(request.timbre, 0.0f, 1.0f);
      p.morph = FiniteClamp(request.morph, 0.0f, 1.0f);
      p.accent = compressed_level_;
      p.note_frequency = 0.0f;
      p.note_frequency_cached = false;
      if (__builtin_expect(request.engine != previous_engine_index_ ||
                           reload_user_data_, 0)) {
        ActivateEngine(request.engine);
        out_post_processor_.Reset();
        previous_engine_index_ = request.engine;
        reload_user_data_ = false;
        held = 0;
      }
      // These engines take each 12-frame control step inside a run, even
      // with new controls. The trigger and output gate must still settle.
      constexpr uint32_t kBlockControls =
          (1u << 2) | (1u << 3) | (1u << 4) |  // six-operator FM
          (1u << 18) | (1u << 20) |            // Particles and Modal
          (1u << 22) | (1u << 23);             // Snare and Hi-hat
      if ((kBlockControls >> request.engine) & 1u) held = 2;
      // The speech engine takes its first chunk by itself, see below.
      settled = direct_state_ != DIRECT_CHANGED && trigger == gate &&
          trigger_state_ == request.gate && TriggerRests(history, gate) &&
          request.engine != 15;
    }

    // Render what is still wanted, as far as the frames share one gate
    // setting and the raw buffers hold them. Only the speech engine can
    // switch between its own envelope and the gate, in the first chunk that
    // has new controls.
    const size_t capacity = raw_capacity_;
    float* const main = raw_buffer_;
    float* const aux = main + capacity;
    Engine* const e = active_engine_;
    bool enveloped = e->post_processing_settings.already_enveloped;
    bool again = true;
    position = end = 0;
    if (!settled) {
      const bool together = request.engine != 15 || chunks;
      p.in_blocks = false;
      do {
        history = (history << 1) | trigger;
        trigger = gate;
        const bool was_high = trigger_state_;
        const bool high = (history >> lag) & 1u;
        trigger_state_ = high;
        p.trigger = !high ? TRIGGER_LOW
            : was_high ? TRIGGER_HIGH : TRIGGER_RISING_EDGE | TRIGGER_HIGH;
        e->Render(p, &main[end], &aux[end], size, &enveloped);
        ++chunks;
        end += size;
        again = together && end < n && end + size <= capacity;
        if (__builtin_expect(
                direct_state_ != (enveloped ? DIRECT_ENVELOPED : DIRECT_GATED),
                0)) {
          PrepareDirect(e->post_processing_settings, enveloped, size);
          again = again && direct_state_ != DIRECT_CHANGED;
        }
        settled = direct_state_ != DIRECT_CHANGED && TriggerRests(history, gate);
      } while (again && !settled);
    }
    if (again) {
      // The delay and output stage are settled for the rest of this request.
      // Engines may still need short calls to finish their control ramps.
      p.trigger = gate ? TRIGGER_HIGH : TRIGGER_LOW;
      if (__builtin_expect(request.engine == 18 && !end && size == kBlockSize &&
                           held + chunks > 1 && n >= kParticleRun, 0)) {
        p.in_blocks = true;
        do {
          RenderParticleRun(p, out, aux_mix);
          ++chunks;
          out += kParticleRun;
          n -= kParticleRun;
        } while (n >= kParticleRun);
        if (!n) break;
      }
      do {
        size_t run = size;
        if (e->steady && size == kBlockSize && held + chunks > 1) {
          // The last short call renders the frames up to a full chunk.
          static_assert(kMaxRunSize <= 65535 && kMaxRunSize % kBlockSize == 0,
                        "one run fills the rest");
          run = capacity - end;
          if (n - end < run) {
            run = (n - end + kBlockSize - 1) / kBlockSize * kBlockSize;
          }
        }
        p.in_blocks = run != size;
        e->Render(p, &main[end], &aux[end], run, &enveloped);
        ++chunks;
        end += run;
      } while (end < n && end + size <= capacity);
    }
    if (limited_outputs_) LimitDirect(limited_outputs_, end);
  }
  raw_position_ = position;
  raw_end_ = end;
  if (chunks) {
    trigger_history_ = history;
    held += chunks;
    held_chunks_ = held < 2 ? held : 2;
  }
  return chunks;
}
#endif  // FM1_PLAITS_DIRECT_OUTPUT

}  // namespace plaits
