/* SPDX-License-Identifier: MIT
 * Integer-control ABI for the upstream Plaits float DSP.
 */
#ifndef DINGHY_PLAITS_C_API_H_
#define DINGHY_PLAITS_C_API_H_

#include <stdint.h>
#include "upstream/plaits_config.h"
#include "upstream/plaits_host.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLAITS_MODEL_COUNT 24u
/* Reserve one extra 64-byte FIFO extension for the opt-in 24-frame source
 * renderer while keeping the default 48-frame FIFO behavior unchanged. The
 * optional float-control cache adds four cached values to each Plaits state. */
#ifndef FM1_PLAITS_VOICE_LEVEL_CACHE
#define FM1_PLAITS_VOICE_LEVEL_CACHE 0
#endif
#ifndef FM1_PLAITS_VOICE_DECAY_CACHE
#define FM1_PLAITS_VOICE_DECAY_CACHE 0
#endif
#if (FM1_PLAITS_VOICE_LEVEL_CACHE != 0 && FM1_PLAITS_VOICE_LEVEL_CACHE != 1) || \
    (FM1_PLAITS_VOICE_DECAY_CACHE != 0 && FM1_PLAITS_VOICE_DECAY_CACHE != 1)
#error "Plaits voice cache selectors must be 0 or 1"
#endif
#if defined(FM1_DEVICE) && defined(FM1_PATTERN_DEVICE) && FM1_PATTERN_DEVICE
#define PLAITS_STATE_BYTES 23040u
#if FM1_PLAITS_CACHE_FLOAT_CONTROLS
#define PLAITS_STATE_ABI_BASE plaits_state_abi_23040_cached
#else
#define PLAITS_STATE_ABI_BASE plaits_state_abi_23040_uncached
#endif
#elif FM1_PLAITS_CACHE_FLOAT_CONTROLS
#define PLAITS_STATE_BYTES_BASE 23576u
#define PLAITS_STATE_ABI_BASE plaits_state_abi_23576
#else
#define PLAITS_STATE_BYTES_BASE 23560u
#define PLAITS_STATE_ABI_BASE plaits_state_abi_23560
#endif
#ifndef PLAITS_STATE_BYTES
/* Host Voice layout grows by 16 bytes for level, 24 for decay, or 32 for
 * both. Device capacities are fixed and checked by the C API static assert. */
#if !defined(FM1_DEVICE)
#define PLAITS_STATE_BYTES (PLAITS_STATE_BYTES_BASE + \
    16u * FM1_PLAITS_VOICE_LEVEL_CACHE + 24u * FM1_PLAITS_VOICE_DECAY_CACHE - \
    8u * FM1_PLAITS_VOICE_LEVEL_CACHE * FM1_PLAITS_VOICE_DECAY_CACHE)
#else
#define PLAITS_STATE_BYTES PLAITS_STATE_BYTES_BASE
#endif
#endif
#define PLAITS_ABI_JOIN_INNER(a, b) a##b
#define PLAITS_ABI_JOIN(a, b) PLAITS_ABI_JOIN_INNER(a, b)
/* Encode host capacity as well as cache layout in the link-time guard. */
#if !defined(FM1_DEVICE) && FM1_PLAITS_VOICE_LEVEL_CACHE && FM1_PLAITS_VOICE_DECAY_CACHE
#define PLAITS_STATE_ABI_SIZED_BASE PLAITS_ABI_JOIN(PLAITS_STATE_ABI_BASE, _host32)
#elif !defined(FM1_DEVICE) && FM1_PLAITS_VOICE_DECAY_CACHE
#define PLAITS_STATE_ABI_SIZED_BASE PLAITS_ABI_JOIN(PLAITS_STATE_ABI_BASE, _host24)
#elif !defined(FM1_DEVICE) && FM1_PLAITS_VOICE_LEVEL_CACHE
#define PLAITS_STATE_ABI_SIZED_BASE PLAITS_ABI_JOIN(PLAITS_STATE_ABI_BASE, _host16)
#else
#define PLAITS_STATE_ABI_SIZED_BASE PLAITS_STATE_ABI_BASE
#endif
#if FM1_PLAITS_VOICE_LEVEL_CACHE && FM1_PLAITS_VOICE_DECAY_CACHE
#define PLAITS_STATE_ABI_SYMBOL PLAITS_ABI_JOIN(PLAITS_STATE_ABI_SIZED_BASE, _level_decay)
#elif FM1_PLAITS_VOICE_LEVEL_CACHE
#define PLAITS_STATE_ABI_SYMBOL PLAITS_ABI_JOIN(PLAITS_STATE_ABI_SIZED_BASE, _level)
#elif FM1_PLAITS_VOICE_DECAY_CACHE
#define PLAITS_STATE_ABI_SYMBOL PLAITS_ABI_JOIN(PLAITS_STATE_ABI_SIZED_BASE, _decay)
#else
#define PLAITS_STATE_ABI_SYMBOL PLAITS_STATE_ABI_SIZED_BASE
#endif
#define PLAITS_STATE_ALIGN 8u
/* Call once during engine setup. The symbol name follows the C API state
 * layout so mismatched C/C++ configuration flags fail at link time. */
#define PLAITS_STATE_ABI_GUARD() PLAITS_STATE_ABI_SYMBOL()
void PLAITS_STATE_ABI_SYMBOL(void);
#define PLAITS_STATE_ABI_VOICE_SYMBOL PLAITS_ABI_JOIN(PLAITS_STATE_ABI_SYMBOL, _voice)
void PLAITS_STATE_ABI_VOICE_SYMBOL(void);

void plaits_state_init(void *state, uint32_t seed);
#if BR_POLY_SUPPORT
/* Experimental compact voice storage. The buffer must be aligned to
 * PLAITS_STATE_ALIGN and have at least plaits_compact_state_bytes(model)
 * bytes. Changing to a model requiring a larger arena requires rebuilding
 * the state; note_on and render safely reject such a change. */
uint32_t plaits_compact_state_bytes(uint32_t model);
int plaits_compact_state_init(void *state, uint32_t bytes, uint32_t model, uint32_t seed);
/* A voice in two separate pieces: the fixed state (header, at most PLAITS_SPLIT_HEADER_BYTES) and the
 * engines' working space (arena). Both aligned to PLAITS_STATE_ALIGN; the arena must hold the model's
 * working space (plaits_compact_state_bytes minus the header: 8 KB, 16 KB for models 15, 18 and 19).
 * The header pointer is the state for every other call. plaits_state_header_bytes is the real size. */
#if defined(FM1_DEVICE) && defined(FM1_PATTERN_DEVICE) && FM1_PATTERN_DEVICE
#define PLAITS_SPLIT_HEADER_BYTES 5632u    /* 5548 measured for 32-bit targets; plaits_c_api.cc asserts it fits */
#else
#define PLAITS_SPLIT_HEADER_BYTES (PLAITS_STATE_BYTES - 16384u)   /* host builds: 64-bit pointers */
#endif
int plaits_split_state_init(void *header, uint32_t header_bytes, void *arena, uint32_t arena_bytes,
                            uint32_t model, uint32_t seed);
extern const uint32_t plaits_state_header_bytes;
#endif
/* Optionally initialize the selected engine before the first render.
 * Once audio has started, only a render can change the active engine. */
void plaits_prepare_model(void *state, uint32_t model);
void plaits_note_on(void *state, uint32_t model, int32_t pitch_q7,
                    uint16_t timbre_q15, uint16_t morph_q15,
                    uint16_t harmonics_q15, uint32_t velocity_0_127);
/* The outer audio layer has already matched the original MIDI key; 128u is
 * the force-release sentinel for this monophonic Plaits state. */
void plaits_note_off(void *state, uint32_t raw_note);
void plaits_all_off(void *state);
uint32_t plaits_quiet(const void *state);
/* The voice's release window (polyphonic voices): today's long window, not the warm-keep table. */
void plaits_skip_frames(void* state, uint32_t n);
uint32_t plaits_quiet_long(const void *state);
/* Plaits models 2-4 (six-operator FM) shape the sound with their own envelopes, which play their release as soon
 * as the Plaits gate drops. Their gate stays up until the track's amp envelope has finished, so the envelope's
 * RELEASE sets the tail; the engine holds its sustain meanwhile. */
#ifndef BR_PLAITS_GATE_FOLLOWS_ENV
#define BR_PLAITS_GATE_FOLLOWS_ENV(model) ((uint32_t)(model) - 2u <= 2u)
#endif
/* Read-only predispatch cost-class query; does not mutate the voice. */
int32_t plaits_active_engine(const void *state);
/* Writes all n frames. Larger requests are split into FIFO-safe chunks. */
void plaits_render(void *state, uint32_t model, int32_t pitch_q7,
                   uint16_t timbre_q15, uint16_t morph_q15,
                   uint16_t harmonics_q15, uint16_t aux_mix_q15,
                   int16_t *out, uint32_t n);

#ifdef __cplusplus
}
#endif

#endif
