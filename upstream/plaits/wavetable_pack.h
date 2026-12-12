/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef PLAITS_WAVETABLE_PACK_H_
#define PLAITS_WAVETABLE_PACK_H_

#include <stdint.h>

/* One selector shared by the resources translation unit and platform C. */
#ifndef FM1_PLAITS_PACK_WAVES
#define FM1_PLAITS_PACK_WAVES 1
#endif

/* Decode the long sine lookup table at boot from its exact quarter-wave form. */
#ifndef FM1_PLAITS_PACK_SINE
#define FM1_PLAITS_PACK_SINE 1
#endif

/* Experimental exact FM sine segment slopes, initialized once before CPU1. */
#ifndef FM1_SIX_OP_SINE_SLOPE_TABLE
#define FM1_SIX_OP_SINE_SLOPE_TABLE 0
#endif
#if FM1_SIX_OP_SINE_SLOPE_TABLE != 0 && FM1_SIX_OP_SINE_SLOPE_TABLE != 1
#error "FM sine slope selector must be 0 or 1"
#endif
/* If enabled with the table, its unit is one shifted phase bit. */
#ifndef FM1_PLAITS_SCALE_SINE_SLOPES
#define FM1_PLAITS_SCALE_SINE_SLOPES 0
#endif
#if FM1_PLAITS_SCALE_SINE_SLOPES != 0 && FM1_PLAITS_SCALE_SINE_SLOPES != 1
#error "FM slope scaling selector must be 0 or 1"
#endif
#ifndef FM1_SIX_OP_SINE_SLOPE_TEST
#define FM1_SIX_OP_SINE_SLOPE_TEST 0
#endif
#if FM1_SIX_OP_SINE_SLOPE_TEST && (!defined(TEST) || !FM1_SIX_OP_SINE_SLOPE_TABLE)
#error "FM sine slope instrumentation is host-test only and requires the table"
#endif
#if FM1_SIX_OP_SINE_SLOPE_TABLE && (!FM1_PLAITS_PACK_SINE || !FM1_PLAITS_PACK_WAVES)
#error "FM sine slopes require packed sine boot initialization"
#endif

/* Reconstruct FM SysEx banks in their original direct-access symbols at boot.
 * Off since 16 Nov 2026: the three banks are read from flash as const data,
 * which returns 12,288 B of .bss for about 3 KB of flash (flash has room on
 * both products; the SMK-37 had 240 B of data RAM left). */
#ifndef FM1_PLAITS_PACK_SYX
#define FM1_PLAITS_PACK_SYX 0
#endif

/* Place only the reconstructed SysEx backing arrays in zeroed .bss. */
#ifndef FM1_PLAITS_SYX_DECODE_TO_BSS
#define FM1_PLAITS_SYX_DECODE_TO_BSS 0
#endif

/* Keep decoder scratch off .pool when this boot-only stack option is enabled. */
#ifndef FM1_PLAITS_WAVES_STACK_SCRATCH
#define FM1_PLAITS_WAVES_STACK_SCRATCH 0
#endif

/* Optional placement for the boot-only delta decoder scratch. When enabled,
 * the scratch is zero-initialized in .bss rather than consuming the runtime
 * audio .pool. The waveform initializer overwrites each decoded block before
 * reading it and completes before CPU1 starts. */
#ifndef FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS
#define FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS 1
#endif

/* Keep boot-only resource reconstruction small without changing DSP codegen. */

#if defined(__clang__)
#define FM1_PLAITS_RESOURCE_INIT_ATTR __attribute__((minsize, noinline))
#elif defined(__GNUC__)
#define FM1_PLAITS_RESOURCE_INIT_ATTR __attribute__((optimize("Os"), noinline))
#else
#define FM1_PLAITS_RESOURCE_INIT_ATTR
#endif

#if FM1_PLAITS_PACK_SINE && !FM1_PLAITS_PACK_WAVES
#error "FM1_PLAITS_PACK_SINE requires the existing pre-CPU1 wave init"
#endif
#if FM1_PLAITS_PACK_SYX && !FM1_PLAITS_PACK_WAVES
#error "FM1_PLAITS_PACK_SYX requires the existing pre-CPU1 wave init"
#endif
#if FM1_PLAITS_SYX_DECODE_TO_BSS != 0 && FM1_PLAITS_SYX_DECODE_TO_BSS != 1
#error "FM1_PLAITS_SYX_DECODE_TO_BSS must be zero or one"
#endif
#if FM1_PLAITS_SYX_DECODE_TO_BSS && !FM1_PLAITS_PACK_SYX
#error "FM1_PLAITS_SYX_DECODE_TO_BSS requires packed SysEx banks"
#endif
#if FM1_PLAITS_WAVES_STACK_SCRATCH && !FM1_PLAITS_PACK_WAVES
#error "FM1_PLAITS_WAVES_STACK_SCRATCH requires packed waveform decoding"
#endif
#if FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS != 0 && \
    FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS != 1
#error "FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS must be zero or one"
#endif
#if FM1_PLAITS_WAVES_BOOT_SCRATCH_BSS && \
    (!FM1_PLAITS_PACK_WAVES || FM1_PLAITS_WAVES_STACK_SCRATCH)
#error "BSS waveform scratch requires packed waves and stack scratch disabled"
#endif

#define FM1_PLAITS_WAVE_SAMPLE_COUNT 25344u
#define FM1_PLAITS_WAVE_BLOCK_SAMPLES 3840u
#define FM1_PLAITS_WAVE_BLOCK_COUNT 7u

#if FM1_PLAITS_PACK_WAVES
/* Call after .pool has been cleared and before CPU1 is started. */
#ifdef __cplusplus
extern "C" {
#endif
int fm1_plaits_waves_init(uint32_t *crc32_out);
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
namespace fm1_plaits_wavepack {

/* Bounded decoder for a single raw LZ4 block (no frame header). */
static inline FM1_PLAITS_RESOURCE_INIT_ATTR bool lz4_decompress_block(
    const uint8_t *src, uint32_t src_size,
    uint8_t *dst, uint32_t dst_capacity, uint32_t *dst_size_out) {
  uint32_t ip = 0;
  uint32_t op = 0;
  if (!src || !dst || !dst_size_out) return false;
  while (ip < src_size) {
    const uint8_t token = src[ip++];
    uint32_t literals = token >> 4;
    if (literals == 15u) {
      uint8_t extension;
      do {
        if (ip >= src_size) return false;
        extension = src[ip++];
        if (literals > UINT32_MAX - extension) return false;
        literals += extension;
      } while (extension == 255u);
    }
    if (literals > src_size - ip || literals > dst_capacity - op) return false;
    for (uint32_t i = 0; i < literals; ++i) dst[op + i] = src[ip + i];
    ip += literals;
    op += literals;
    if (ip == src_size) {
      *dst_size_out = op;
      return true;
    }
    if (src_size - ip < 2u) return false;
    const uint32_t offset = (uint32_t)src[ip] | ((uint32_t)src[ip + 1] << 8);
    ip += 2u;
    if (offset == 0u || offset > op) return false;
    uint32_t match = token & 15u;
    if (match == 15u) {
      uint8_t extension;
      do {
        if (ip >= src_size) return false;
        extension = src[ip++];
        if (match > UINT32_MAX - extension) return false;
        match += extension;
      } while (extension == 255u);
    }
    if (match > UINT32_MAX - 4u) return false;
    match += 4u;
    if (match > dst_capacity - op) return false;
    for (uint32_t i = 0; i < match; ++i) dst[op + i] = dst[op + i - offset];
    op += match;
  }
  return false;
}

static inline int16_t bits_to_i16(uint16_t bits) {
  return bits < 0x8000u ? (int16_t)bits : (int16_t)((int32_t)bits - 65536);
}

/* The two byte planes hold zigzag-encoded third differences. Reset
 * all three accumulators per block and integrate modulo 2^16. */
static inline FM1_PLAITS_RESOURCE_INIT_ATTR bool decode_delta_block(
    const uint8_t *src, uint32_t src_size,
    int16_t *dst, uint32_t sample_count) {
  if (!src || !dst || sample_count == 0u ||
      sample_count > FM1_PLAITS_WAVE_BLOCK_SAMPLES ||
      src_size != 2u * sample_count) return false;
  uint32_t sample = 0;
  uint32_t velocity = 0;
  uint32_t acceleration = 0;
  for (uint32_t i = 0; i < sample_count; ++i) {
    const uint32_t value = src[i] | ((uint32_t)src[sample_count + i] << 8);
    acceleration += (value >> 1) ^ (0u - (value & 1u));
    velocity += acceleration;
    sample += velocity;
    dst[i] = bits_to_i16((uint16_t)sample);
  }
  return true;
}

static inline FM1_PLAITS_RESOURCE_INIT_ATTR uint32_t crc32_sample(
    uint32_t crc, int16_t sample) {
  const uint16_t bits = (uint16_t)sample;
  const uint8_t bytes[2] = {(uint8_t)bits, (uint8_t)(bits >> 8)};
  for (uint32_t b = 0; b < 2u; ++b) {
    crc ^= bytes[b];
    for (uint32_t bit = 0; bit < 8u; ++bit) {
      crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
  }
  return crc;
}

}  // namespace fm1_plaits_wavepack
#endif  // __cplusplus
#endif  // FM1_PLAITS_PACK_WAVES

#endif  // PLAITS_WAVETABLE_PACK_H_
