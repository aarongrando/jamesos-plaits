/* SPDX-License-Identifier: MIT
 * Integer-control adapter for the upstream Plaits reference DSP.
 * Copyright 2026.
 */
#include "plaits_c_api.h"
#include "upstream/plaits_host.h"

#include <new>
#include <string.h>

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/voice.h"
#include "stmlib/utils/random.h"

#ifndef FM1_PLAITS_AUX_MIX_Q15_SHIFT
#define FM1_PLAITS_AUX_MIX_Q15_SHIFT 0
#endif

namespace {

static const uint32_t kOutputRate = FM1_AUDIO_RATE_HZ;
#if (0 + 1 + \
     0 + 0) > 1
#error "Select at most one non-default Plaits source-rate experiment"
#endif
#if PLAITS_INTERNAL_SAMPLE_RATE != 44100
#error "FM1_PLAITS_SOURCE_RATE_44100 requires all Plaits units to build at 44.1 kHz"
#endif
static const uint32_t kPhaseStepNumerator = 1u;
static const uint32_t kPhaseDenominator = 1u;
static const uint32_t kPhaseIndexStep =
    kPhaseStepNumerator / kPhaseDenominator;
static const uint32_t kPhaseRemainderStep =
    kPhaseStepNumerator % kPhaseDenominator;
#define FM1_PLAITS_NATIVE_RATE \
    ((0 && 0) || \
     (0 && 0))
static_assert(plaits::kSampleRateHz == PLAITS_INTERNAL_SAMPLE_RATE,
              "Plaits wrapper and upstream translation units use different rates");
#if PLAITS_USE_RENDER_CHUNK24
static const uint32_t kFifoFrames =
    0 && !FM1_PLAITS_NATIVE_RATE ? 62u : 64u;
#else
static const uint32_t kFifoFrames =
    0 && !FM1_PLAITS_NATIVE_RATE ? 46u : 48u;
#endif
#if PLAITS_USE_RENDER_CHUNK24
static const uint32_t kMaxRenderFrames = plaits::kMaxBlockSize;
#else
static const uint32_t kMaxRenderFrames = plaits::kBlockSize;
#endif
static_assert(kMaxRenderFrames <= plaits::kMaxBlockSize,
              "Plaits source render chunk exceeds the engine maximum");
/* plaits_render splits public requests at 32 output frames. The 48 kHz path
 * needs at most 36 source frames for one such request; 38.4 kHz needs at most
 * 29. Since the FIFO is below that lookahead before appending, a fixed render
 * chunk needs at most max-required + chunk - 1 slots. */
static const uint32_t kMaxRequiredFrames = 36u;
static_assert(kFifoFrames >= kMaxRequiredFrames + kMaxRenderFrames - 1u,
              "Plaits FIFO cannot hold one render chunk plus lookahead");
static const uint32_t kQuietFrames = 3u * kOutputRate;
/* Once the track envelope is off the voice's output is discarded, so the
 * quiet period only keeps the engine state warm for the next note. Kick,
 * snare and hi-hat (engines 21-23) decay on their own and stop rendering
 * after 0.75 s instead of 3 s. */
/* FM1_PLAITS_WARM_KEEP_TABLE: how long an engine keeps rendering (output discarded) after its release, per
 * model, in milliseconds. Measured on the host (tests/probe_plaits_warm.cc, 24 models x 3 parameter sets x 3 notes x
 * same/other next note x windows 0 ms .. 3 s, the next note's first 2 s against today's window):
 *  - models 1-5, 10, 13: the next note is sample for sample identical with a window of 0 (note-on resets all of
 *    their state): 0 ms;
 *  - models 11, 12: differences of a few LSB, no larger than the 3 s vs 12 s difference that today's window already
 *    has: 64 ms;
 *  - models 0, 6-9, 14, 16, 19, 20, 22, 23 carry free-running phase or noise that no window short of today's
 *    reproduces sample for sample (even 3 s against 12 s differs); the level and the first 30 ms of the next note stay
 *    within the same spread as that difference (same sound, another phase): 64 ms;
 *  - models 15, 17, 18 show a real difference at short windows (a missing or changed attack, level) and model 21 (kick)
 *    a level change: they keep today's window.
 * 0 here is today's behaviour: set FM1_PLAITS_WARM_KEEP_TABLE to 0. */
static const uint16_t kQuietMs[24] = {
    64, 0, 0, 0, 0, 0, 64, 64, 64, 64, 0, 64,
    64, 0, 64, 3000, 64, 3000, 3000, 64, 64, 750, 64, 64};
static inline uint32_t QuietFramesLong(uint32_t model) {
  if (model >= 21u && model <= 23u) return (3u * kOutputRate) / 4u;
  return kQuietFrames;
}
/* The monophonic track renders while its envelope is on regardless, so only the warm-keep window is the table's.
 * A polyphonic voice has no such envelope here: its quiet state IS how long its release is rendered, so the
 * voice paths use plaits_quiet_long (today's window). */
static inline uint32_t QuietFramesFor(uint32_t model) {
  if (model < 24u) return static_cast<uint32_t>(
      (static_cast<uint64_t>(kQuietMs[model]) * kOutputRate) / 1000u);
  return QuietFramesLong(model);
}

struct PlaitsState {
#if BR_POLY_SUPPORT
  explicit PlaitsState(uint32_t seed, void *arena, uint32_t arena_bytes)
      : allocator(arena, arena_bytes), random_state(seed ? seed : 1u),
        model(0), pitch_q7(69 * 128), timbre_q15(0),
        morph_q15(0), harmonics_q15(0), velocity(127), gate(0),
        fifo_count(0), phase_q16(0), quiet_frames(kQuietFrames),
        last_rendered_gate(0), retrigger_low_pending(0), arena_capacity(arena_bytes) {
#else
  explicit PlaitsState(uint32_t seed)
      : allocator(arena, sizeof(arena)), random_state(seed ? seed : 1u),
        model(0), pitch_q7(69 * 128), timbre_q15(0),
        morph_q15(0), harmonics_q15(0), velocity(127), gate(0),
        fifo_count(0), phase_q16(0), quiet_frames(kQuietFrames),
        last_rendered_gate(0), retrigger_low_pending(0) {
#endif
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
    note = 69.0f;
    timbre = morph = harmonics = 0.0f;
#endif
    voice.Init(&allocator);
    memset(fifo, 0, sizeof(fifo));
  }

  plaits::Voice voice;
  stmlib::BufferAllocator allocator;
#if !BR_POLY_SUPPORT
  uint8_t arena[16384];
#endif
  plaits::Voice::Frame fifo[kFifoFrames];
  uint32_t random_state;
  uint32_t model;
  int32_t pitch_q7;
  uint16_t timbre_q15;
  uint16_t morph_q15;
  uint16_t harmonics_q15;
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
  float note;
  float timbre;
  float morph;
  float harmonics;
#endif
  uint32_t velocity;
  uint32_t gate;
  uint32_t fifo_count;
  uint32_t phase_q16;
  uint32_t quiet_frames;
#if BR_POLY_SUPPORT
  uint8_t last_rendered_gate;
  uint8_t retrigger_low_pending;
  uint16_t arena_capacity;
#else
  uint32_t last_rendered_gate;
  uint32_t retrigger_low_pending;
#endif
};

#if BR_POLY_SUPPORT
static const uint32_t kFullArenaBytes = 16384u;
static const uint32_t kCompactArenaBytes = 8192u;
static uint32_t ArenaBytesForModel(uint32_t model) {
  return model == 15u || model == 18u || model == 19u ? kFullArenaBytes : kCompactArenaBytes;
}
static size_t StateHeaderBytes() { return (sizeof(PlaitsState) + 7u) & ~size_t(7u); }
#endif


inline uint32_t RenderFramesForModel(uint32_t model) {
#if   FM1_PLAITS_RENDER_CHUNK24_MODEL_MASK || FM1_MODAL20_RENDER_CHUNK24
  return ((FM1_PLAITS_RENDER_CHUNK24_MODEL_MASK & (1u << model)) ||
          (FM1_MODAL20_RENDER_CHUNK24 && model == 20u))
      ? plaits::kMaxBlockSize : plaits::kBlockSize;
#else
  (void)model;
  return plaits::kBlockSize;
#endif
}

#if BR_POLY_SUPPORT
static_assert(((sizeof(PlaitsState) + 7u) & ~size_t(7u)) + 16384u <= PLAITS_STATE_BYTES,
              "increase PLAITS_STATE_BYTES for the Plaits reference state");
#if defined(FM1_DEVICE) && defined(FM1_PATTERN_DEVICE) && FM1_PATTERN_DEVICE
static_assert(6u * (((sizeof(PlaitsState) + 7u) & ~size_t(7u)) + 8192u) <= 4u * PLAITS_STATE_BYTES,
              "six compact voices do not fit the four existing DSP slots");
#endif
#else
static_assert(sizeof(PlaitsState) <= PLAITS_STATE_BYTES,
              "increase PLAITS_STATE_BYTES for the Plaits reference state");
#endif
static_assert((PLAITS_STATE_BYTES & 7u) == 0u,
              "Plaits state cap must preserve native eight-byte alignment");
static_assert(alignof(PlaitsState) <= 8u,
              "Plaits state needs a larger published alignment");

inline float UnitQ15(uint16_t value) {
  return static_cast<float>(value) * (1.0f / 32767.0f);
}

inline float PitchQ7(int32_t value) {
  return static_cast<float>(value) * (1.0f / 128.0f);
}

inline int32_t MixAuxQ15(int32_t weighted) {
#if FM1_PLAITS_AUX_MIX_Q15_SHIFT && (1 || FM1_PLAITS_NATIVE_RATE)
  /* The int16 channels are blended with nonnegative weights summing to 32767.
   * Divide by 32768 instead: this is at most one output LSB away and avoids
   * a non-power-of-two quotient in the per-sample output path. */
  return weighted >> 15;
#else
  return weighted / 32767;
#endif
}



/* Tell the voice which output the mix will not read: AUX with the mix at 0,
 * OUT with it at full. The voice and the engines then leave that side
 * unrendered. When a side comes back into the mix, the frames still queued
 * from before hold nothing valid for it, so they are given silence there. */
inline void SelectOutputs(PlaitsState* s, uint32_t aux_mix_q15) {
  const uint8_t skip = !aux_mix_q15 ? plaits::ENGINE_SKIP_AUX
      : aux_mix_q15 >= 32767u ? plaits::ENGINE_SKIP_OUT : 0;
  const uint8_t stale = s->voice.rendered_output_skip() & ~skip;
  if (stale) {
    for (uint32_t i = 0; i < s->fifo_count; ++i) {
      if (stale & plaits::ENGINE_SKIP_OUT) s->fifo[i].out = 0;
      if (stale & plaits::ENGINE_SKIP_AUX) s->fifo[i].aux = 0;
    }
  }
  s->voice.set_output_skip(skip);
}

void AppendFrames(PlaitsState* s, const plaits::Patch& patch,
                  plaits::Modulations& mod, uint32_t frames) {
  if (!frames || frames > kMaxRenderFrames ||
      s->fifo_count + frames > kFifoFrames) return;
  /* Control values remain constant while this output block fills the FIFO. */
  const bool force_low = s->retrigger_low_pending != 0u;
  mod.trigger = (!force_low && s->gate) ? 1.0f : 0.0f;
  mod.level = static_cast<float>(s->velocity) * (1.0f / 127.0f);
  /* FIFO capacity was checked above, so the reference Voice can render
   * directly into its final storage instead of staging/copying 12 frames. */
  plaits::Voice::Frame* block = &s->fifo[s->fifo_count];

  const uint32_t previous_rng = stmlib::Random::state();
  stmlib::Random::Seed(s->random_state);
  s->voice.Render(patch, mod, block, frames);
  s->random_state = stmlib::Random::state();
  stmlib::Random::Seed(previous_rng);
  if (force_low) s->retrigger_low_pending = 0u;
  s->last_rendered_gate = (!force_low && s->gate) ? 1u : 0u;

  s->fifo_count += frames;
}

void UpdateControls(PlaitsState* s, uint32_t model, int32_t pitch_q7,
                    uint16_t timbre_q15, uint16_t morph_q15,
                    uint16_t harmonics_q15) {
  if (model >= PLAITS_MODEL_COUNT) model = PLAITS_MODEL_COUNT - 1u;
  if (timbre_q15 > 32767u) timbre_q15 = 32767u;
  if (morph_q15 > 32767u) morph_q15 = 32767u;
  if (harmonics_q15 > 32767u) harmonics_q15 = 32767u;
  s->model = model;
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
  if (s->pitch_q7 != pitch_q7) s->note = PitchQ7(pitch_q7);
  if (s->timbre_q15 != timbre_q15) s->timbre = UnitQ15(timbre_q15);
  if (s->morph_q15 != morph_q15) s->morph = UnitQ15(morph_q15);
  if (s->harmonics_q15 != harmonics_q15)
    s->harmonics = UnitQ15(harmonics_q15);
#endif
  s->pitch_q7 = pitch_q7;
  s->timbre_q15 = timbre_q15;
  s->morph_q15 = morph_q15;
  s->harmonics_q15 = harmonics_q15;
}

/* The large-call wrapper reuses the same bounded render body as the legacy
 * 32-frame recursion, but shares its prepared controls across all chunks. */
inline void RenderPreparedChunk(PlaitsState* s,
                                const plaits::Patch& patch,
                                plaits::Modulations& mod,
                                uint16_t aux_mix_q15,
                                int16_t* out,
                                uint32_t n) {
  if (aux_mix_q15 > 32767u) aux_mix_q15 = 32767u;
  const uint32_t out_gain = 32767u - aux_mix_q15;
  SelectOutputs(s, aux_mix_q15);
  uint32_t index = 0u;
  uint32_t phase_remainder = s->phase_q16;
  // Fill exactly far enough for this output block before entering its sample
  // loop. The 44.1 kHz path is unity-rate; 32 kHz advances by 320/441,
  // 38.4 kHz by 128/147, and 48 kHz by 160/147 source frames per output sample.
  if (n) {
    const uint32_t required = n;
    while (s->fifo_count < required) {
      const uint32_t previous_count = s->fifo_count;
      const uint32_t frames = RenderFramesForModel(s->model);
      AppendFrames(s, patch, mod, frames);
      if (s->fifo_count == previous_count) break;
    }
  }
#if FM1_PLAITS_NATIVE_RATE
  /* The FIFO is filled above; native output consumes one source frame per
   * output frame. Move the bounds check outside the common sample loop. */
  const uint32_t available = s->fifo_count < n ? s->fifo_count : n;
  for (uint32_t i = 0; i < available; ++i) {
    int32_t sample;
    if (!aux_mix_q15) {
      sample = s->fifo[i].out;
    } else {
      const int32_t weighted =
          static_cast<int32_t>(s->fifo[i].out) * out_gain +
          static_cast<int32_t>(s->fifo[i].aux) * aux_mix_q15;
      sample = MixAuxQ15(weighted);
    }
    out[i] = static_cast<int16_t>(sample);
  }
  for (uint32_t i = available; i < n; ++i) out[i] = 0;
  index = available;
#else
  for (uint32_t i = 0; i < n; ++i) {
    if (s->fifo_count <= index) { out[i] = 0; continue; }
    /* Native source and output rates coincide, so the FIFO sample is already
     * at the requested time. Avoid the interpolator and its lookahead read. */
    int32_t sample;
    if (!aux_mix_q15) {
      sample = s->fifo[index].out;
    } else {
      const int32_t weighted =
          static_cast<int32_t>(s->fifo[index].out) * out_gain +
          static_cast<int32_t>(s->fifo[index].aux) * aux_mix_q15;
      sample = MixAuxQ15(weighted);
    }
    out[i] = static_cast<int16_t>(sample);
    ++index;
  }
#endif
  const uint32_t consumed = index;
  if (consumed && consumed <= s->fifo_count) {
    if (consumed < s->fifo_count) {
      memmove(s->fifo, s->fifo + consumed,
              (s->fifo_count - consumed) * sizeof(s->fifo[0]));
    }
    s->fifo_count -= consumed;
  }
  s->phase_q16 = phase_remainder;
  if (!s->gate) {
    s->quiet_frames += n;
    if (s->quiet_frames > kQuietFrames) s->quiet_frames = kQuietFrames;
  } else {
    s->quiet_frames = 0u;
  }
}


}  // namespace

extern "C" {

void PLAITS_STATE_ABI_SYMBOL(void) { PLAITS_STATE_ABI_VOICE_SYMBOL(); }

__attribute__((minsize, noinline)) void plaits_state_init(void* state, uint32_t seed) {
  if (!state) return;
#if BR_POLY_SUPPORT
  size_t header = StateHeaderBytes();
  memset(state, 0, header + kFullArenaBytes);
  new (state) PlaitsState(seed, static_cast<uint8_t*>(state) + header, kFullArenaBytes);
}

uint32_t plaits_compact_state_bytes(uint32_t model) {
  if (model >= PLAITS_MODEL_COUNT) return 0u;
  return static_cast<uint32_t>(StateHeaderBytes()) + ArenaBytesForModel(model);
}

BR_POLY_COLD int plaits_compact_state_init(void* state, uint32_t bytes, uint32_t model, uint32_t seed) {
  const uint32_t need = plaits_compact_state_bytes(model);
  if (!state || !need || bytes < need || (reinterpret_cast<uintptr_t>(state) & 7u)) return 0;
  const uint32_t arena_bytes = ArenaBytesForModel(model);
  const size_t header = StateHeaderBytes();
  memset(state, 0, need);
  new (state) PlaitsState(seed, static_cast<uint8_t*>(state) + header, arena_bytes);
  return 1;
#else
  memset(state, 0, sizeof(PlaitsState));
  new (state) PlaitsState(seed);
#endif
}

#if BR_POLY_SUPPORT
static_assert(((sizeof(PlaitsState) + 7u) & ~size_t(7u)) <= PLAITS_SPLIT_HEADER_BYTES,
              "the split voice header no longer fits PLAITS_SPLIT_HEADER_BYTES");
extern "C" const uint32_t plaits_state_header_bytes =
    static_cast<uint32_t>((sizeof(PlaitsState) + 7u) & ~size_t(7u));

BR_POLY_COLD int plaits_split_state_init(void* header, uint32_t header_bytes, void* arena, uint32_t arena_bytes,
                                         uint32_t model, uint32_t seed) {
  const size_t size = StateHeaderBytes();
  if (!header || !arena || model >= PLAITS_MODEL_COUNT || header_bytes < size ||
      arena_bytes < ArenaBytesForModel(model) || arena_bytes > 65535u ||
      (reinterpret_cast<uintptr_t>(header) & 7u) || (reinterpret_cast<uintptr_t>(arena) & 7u)) return 0;
  memset(header, 0, size);
  memset(arena, 0, arena_bytes);
  new (header) PlaitsState(seed, static_cast<uint8_t*>(arena), arena_bytes);
  return 1;
}
#endif

BR_POLY_COLD void plaits_prepare_model(void* state, uint32_t model) {
#if FM1_PLAITS_PREWARM_MODEL
  if (!state) return;
  if (model >= PLAITS_MODEL_COUNT) model = PLAITS_MODEL_COUNT - 1u;
  PlaitsState* s = static_cast<PlaitsState*>(state);
#if BR_POLY_SUPPORT
  if (ArenaBytesForModel(model) > s->arena_capacity) return;
#endif
  const uint32_t previous_rng = stmlib::Random::state();
  stmlib::Random::Seed(s->random_state);
  s->voice.PrepareEngine(static_cast<int>(model));
  s->random_state = stmlib::Random::state();
  stmlib::Random::Seed(previous_rng);
#else
  (void)state;
  (void)model;
#endif
}

BR_POLY_COLD void plaits_note_on(void* state, uint32_t model, int32_t pitch_q7,
                    uint16_t timbre_q15, uint16_t morph_q15,
                    uint16_t harmonics_q15, uint32_t velocity_0_127) {
  if (!state) return;
  PlaitsState* s = static_cast<PlaitsState*>(state);
#if BR_POLY_SUPPORT
  if (ArenaBytesForModel(model) > s->arena_capacity) return;
#endif
  UpdateControls(s, model, pitch_q7, timbre_q15, morph_q15, harmonics_q15);
  if (s->last_rendered_gate) s->retrigger_low_pending = 1u;
  s->gate = 1u;
  s->velocity = velocity_0_127 > 127u ? 127u : velocity_0_127;
  s->quiet_frames = 0u;
}

void plaits_note_off(void* state, uint32_t raw_note) {
  if (!state) return;
  PlaitsState* s = static_cast<PlaitsState*>(state);
  if (s->gate && raw_note == 128u) {
    s->gate = 0u;
    s->quiet_frames = 0u;
  }
}

void plaits_all_off(void* state) {
  if (!state) return;
  PlaitsState* s = static_cast<PlaitsState*>(state);
  const bool was_active = s->gate || s->last_rendered_gate ||
      s->retrigger_low_pending;
  s->gate = 0u;
  if (was_active) s->quiet_frames = 0u;
}

uint32_t plaits_quiet_long(const void* state) {
  if (!state) return 1u;
  const PlaitsState* s = static_cast<const PlaitsState*>(state);
  return !s->gate && s->quiet_frames >= QuietFramesLong(s->model);
}

/* A block of n frames that the caller did not render because plaits_quiet(): keep counting the time since the
 * release, so that plaits_quiet_long (today's window; the cold-start stagger decision) elapses exactly when it
 * would have with the engine rendering. */
void plaits_skip_frames(void* state, uint32_t n) {
  if (!state) return;
  PlaitsState* s = static_cast<PlaitsState*>(state);
  if (!s->gate) {
    s->quiet_frames += n;
    if (s->quiet_frames > kQuietFrames) s->quiet_frames = kQuietFrames;
  }
}

uint32_t plaits_quiet(const void* state) {
  if (!state) return 1u;
  const PlaitsState* s = static_cast<const PlaitsState*>(state);
  return !s->gate && s->quiet_frames >= QuietFramesFor(s->model);
}

int32_t plaits_active_engine(const void* state) {
  if (!state) return -1;
  const PlaitsState* s = static_cast<const PlaitsState*>(state);
  return s->voice.active_engine();
}

#if defined(TEST)
/* Host-only visibility for exact state-transition comparisons. */
void plaits_test_metadata(const void* state, uint32_t words[9]) {
  if (!state || !words) return;
  const PlaitsState* s = static_cast<const PlaitsState*>(state);
  words[0] = s->random_state;
  words[1] = s->model;
  words[2] = s->velocity;
  words[3] = s->gate;
  words[4] = s->fifo_count;
  words[5] = s->phase_q16;
  words[6] = s->quiet_frames;
  words[7] = s->last_rendered_gate;
  words[8] = s->retrigger_low_pending;
}
#endif

void plaits_render(void* state, uint32_t model, int32_t pitch_q7,
                   uint16_t timbre_q15, uint16_t morph_q15,
                   uint16_t harmonics_q15, uint16_t aux_mix_q15,
                   int16_t* out, uint32_t n) {
  if (!state || !out) return;
#if BR_POLY_SUPPORT
  if (ArenaBytesForModel(model) > static_cast<PlaitsState*>(state)->arena_capacity) {
    memset(out, 0, n * sizeof(*out));
    return;
  }
#endif
  /* Keep each source render within the adapter's bounded FIFO window while
   * honoring a larger caller block. Splitting here makes a 64-frame request
   * exactly equivalent to two existing 32-frame calls. */
  if (n > 32u) {
    PlaitsState* s = static_cast<PlaitsState*>(state);
    UpdateControls(s, model, pitch_q7, timbre_q15, morph_q15, harmonics_q15);
    plaits::Patch patch;
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
    patch.note = s->note;
    patch.harmonics = s->harmonics;
    patch.timbre = s->timbre;
    patch.morph = s->morph;
#else
    patch.note = PitchQ7(s->pitch_q7);
    patch.harmonics = UnitQ15(s->harmonics_q15);
    patch.timbre = UnitQ15(s->timbre_q15);
    patch.morph = UnitQ15(s->morph_q15);
#endif
    patch.frequency_modulation_amount = 0.0f;
    patch.timbre_modulation_amount = 0.0f;
    patch.morph_modulation_amount = 0.0f;
    patch.engine = static_cast<int>(s->model);
    patch.decay = 0.5f;
    patch.lpg_colour = 0.0f;
    plaits::Modulations mod;
    mod.engine = 0.0f;
    mod.note = 0.0f;
    mod.frequency = 0.0f;
    mod.harmonics = 0.0f;
    mod.timbre = 0.0f;
    mod.morph = 0.0f;
    mod.trigger = 0.0f;
    mod.level = 0.0f;
    mod.frequency_patched = false;
    mod.timbre_patched = false;
    mod.morph_patched = false;
    mod.trigger_patched = true;
    mod.level_patched = true;
    uint32_t offset = 0u;
    while (offset < n) {
      uint32_t chunk = n - offset;
      if (chunk > 32u) chunk = 32u;
      RenderPreparedChunk(s, patch, mod, aux_mix_q15, out + offset, chunk);
      offset += chunk;
    }
    return;
  }
  if (n > 32u) {
    uint32_t offset = 0u;
    while (offset < n) {
      uint32_t chunk = n - offset;
      if (chunk > 32u) chunk = 32u;
      plaits_render(state, model, pitch_q7, timbre_q15, morph_q15,
                    harmonics_q15, aux_mix_q15, out + offset, chunk);
      offset += chunk;
    }
    return;
  }
  PlaitsState* s = static_cast<PlaitsState*>(state);
  UpdateControls(s, model, pitch_q7, timbre_q15, morph_q15, harmonics_q15);
  plaits::Patch patch;
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
  patch.note = s->note;
  patch.harmonics = s->harmonics;
  patch.timbre = s->timbre;
  patch.morph = s->morph;
#else
  patch.note = PitchQ7(s->pitch_q7);
  patch.harmonics = UnitQ15(s->harmonics_q15);
  patch.timbre = UnitQ15(s->timbre_q15);
  patch.morph = UnitQ15(s->morph_q15);
#endif
  patch.frequency_modulation_amount = 0.0f;
  patch.timbre_modulation_amount = 0.0f;
  patch.morph_modulation_amount = 0.0f;
  patch.engine = static_cast<int>(s->model);
  patch.decay = 0.5f;
  patch.lpg_colour = 0.0f;
  plaits::Modulations mod;
  mod.engine = 0.0f;
  mod.note = 0.0f;
  mod.frequency = 0.0f;
  mod.harmonics = 0.0f;
  mod.timbre = 0.0f;
  mod.morph = 0.0f;
  mod.trigger = 0.0f;
  mod.level = 0.0f;
  mod.frequency_patched = false;
  mod.timbre_patched = false;
  mod.morph_patched = false;
  mod.trigger_patched = true;
  mod.level_patched = true;
  if (aux_mix_q15 > 32767u) aux_mix_q15 = 32767u;
  const uint32_t out_gain = 32767u - aux_mix_q15;
  SelectOutputs(s, aux_mix_q15);
  uint32_t index = 0u;
  uint32_t phase_remainder = s->phase_q16;
  // Fill exactly far enough for this output block before entering its sample
  // loop. The 44.1 kHz experiment is unity-rate and needs no interpolation
  // lookahead; 32 kHz advances by 320/441 and 48 kHz by 160/147 source frames
  // per output sample.
  if (n) {
    const uint32_t required = n;
    while (s->fifo_count < required) {
      const uint32_t previous_count = s->fifo_count;
      const uint32_t frames = RenderFramesForModel(s->model);
      AppendFrames(s, patch, mod, frames);
      if (s->fifo_count == previous_count) break;
    }
  }
#if FM1_PLAITS_NATIVE_RATE
  /* The FIFO is filled above; native output consumes one source frame per
   * output frame. Move the bounds check outside the common sample loop. */
  const uint32_t available = s->fifo_count < n ? s->fifo_count : n;
  for (uint32_t i = 0; i < available; ++i) {
    int32_t sample;
    if (!aux_mix_q15) {
      sample = s->fifo[i].out;
    } else {
      const int32_t weighted =
          static_cast<int32_t>(s->fifo[i].out) * out_gain +
          static_cast<int32_t>(s->fifo[i].aux) * aux_mix_q15;
      sample = MixAuxQ15(weighted);
    }
    out[i] = static_cast<int16_t>(sample);
  }
  for (uint32_t i = available; i < n; ++i) out[i] = 0;
  index = available;
#else
  for (uint32_t i = 0; i < n; ++i) {
    if (s->fifo_count <= index) { out[i] = 0; continue; }
    /* Native source and output rates coincide, so the FIFO sample is already
     * at the requested time. Avoid the interpolator and its lookahead read. */
    int32_t sample;
    if (!aux_mix_q15) {
      sample = s->fifo[index].out;
    } else {
      const int32_t weighted =
          static_cast<int32_t>(s->fifo[index].out) * out_gain +
          static_cast<int32_t>(s->fifo[index].aux) * aux_mix_q15;
      sample = MixAuxQ15(weighted);
    }
    out[i] = static_cast<int16_t>(sample);
    ++index;
  }
#endif
  const uint32_t consumed = index;
  if (consumed && consumed <= s->fifo_count) {
    if (consumed < s->fifo_count) {
      memmove(s->fifo, s->fifo + consumed,
              (s->fifo_count - consumed) * sizeof(s->fifo[0]));
    }
    s->fifo_count -= consumed;
  }
  s->phase_q16 = phase_remainder;
  if (!s->gate) {
    s->quiet_frames += n;
    if (s->quiet_frames > kQuietFrames) s->quiet_frames = kQuietFrames;
  } else {
    s->quiet_frames = 0u;
  }
}

}  // extern "C"
