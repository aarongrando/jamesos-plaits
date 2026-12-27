/* CRC and the two nonzero residues at the original sine's zero crossings. */
#define FM1_PLAITS_PACKED_SINE_CRC32 UINT32_C(0x6fad9fe4)
static const uint16_t fm1_lut_sine_correction_indices[2] = {256u, 512u};
static const uint32_t fm1_lut_sine_correction_bits[2] = {
    UINT32_C(0x250d3132), UINT32_C(0xa58d3132),
};
