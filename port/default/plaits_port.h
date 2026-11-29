/* SPDX-License-Identifier: MIT */
/* Default port: what the package needs from the firmware around it, with the
 * values of an FM-1 with polyphony at its 44.1 kHz output and no diagnostics.
 * A firmware with its own definitions supplies its own plaits_port.h instead
 * (see upstream/plaits_host.h); JamesOS does.
 *
 * A port header provides:
 *   BR_POLY_SUPPORT, BR_POLY_COLD       compact voice state for polyphony
 *   FM1_NATIVE_OUTPUT_32K / _48K,       output rate of the unit
 *   FM1_AUDIO_RATE_HZ
 *   FM1_DRUM_PROFILE                    0, or 1 with fm1_drum_profile_* hooks
 *   BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
 *                                       0, or 1 with br_audio_model_substage_*
 *   FM1_FAST_CONST                      placement of read-mostly audio tables
 *   FM1_BRAIDS_PACK_WT_WAVES            0, or 1 with fm1_braids_wt_waves_init()
 * and, when FM1_PATTERN_DEVICE_CANDIDATE is 1 on a device, the linker symbol
 * br_ps_target_arena (at least 7,756 bytes, free while the waves are unpacked
 * at start-up). */
#ifndef PLAITS_PORT_DEFAULT_H_
#define PLAITS_PORT_DEFAULT_H_

#include <stdint.h>

/* Compact per-voice state used by six-voice polyphony. */
#ifndef BR_POLY_SUPPORT
#define BR_POLY_SUPPORT 1
#endif
#ifndef BR_POLY_COLD
#if BR_POLY_SUPPORT && defined(__clang__)
#define BR_POLY_COLD __attribute__((noinline, minsize))
#elif BR_POLY_SUPPORT
#define BR_POLY_COLD __attribute__((noinline))
#else
#define BR_POLY_COLD
#endif
#endif

/* Output rate. Both selectors 0 is the 44.1 kHz output of the FM-1 and SMK-37. */
#ifndef FM1_NATIVE_OUTPUT_32K
#define FM1_NATIVE_OUTPUT_32K 0
#endif
#ifndef FM1_NATIVE_OUTPUT_48K
#define FM1_NATIVE_OUTPUT_48K 0
#endif
#if FM1_NATIVE_OUTPUT_32K && FM1_NATIVE_OUTPUT_48K
#error "Select only one native output-rate profile"
#endif
#ifndef FM1_AUDIO_RATE_HZ
#if FM1_NATIVE_OUTPUT_32K
#define FM1_AUDIO_RATE_HZ 32000u
#elif FM1_NATIVE_OUTPUT_48K
#define FM1_AUDIO_RATE_HZ 48000u
#else
#define FM1_AUDIO_RATE_HZ 44100u
#endif
#endif

/* Timing hooks of JamesOS's diagnostics builds: off. */
#ifndef FM1_DRUM_PROFILE
#define FM1_DRUM_PROFILE 0
#endif
#ifndef BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG
#define BR_AUDIO_FAILURE_JOB_MODEL_SUBSTAGE_PROFILE_DIAG 0
#endif

/* Read-mostly audio tables go to RAM on the device (the linker script places
 * .data.fast_const); flash reads are slower there. */
#ifndef FM1_FAST_CONST
#if defined(FM1_DEVICE) && defined(__APPLE__)
#define FM1_FAST_CONST __attribute__((section("__DATA,fast_const"), used))
#elif defined(FM1_DEVICE)
#define FM1_FAST_CONST __attribute__((section(".data.fast_const"), used))
#else
#define FM1_FAST_CONST
#endif
#endif

/* The Braids wavetable is not part of this package. */
#ifndef FM1_BRAIDS_PACK_WT_WAVES
#define FM1_BRAIDS_PACK_WT_WAVES 0
#endif

#endif  /* PLAITS_PORT_DEFAULT_H_ */
