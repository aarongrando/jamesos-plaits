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
// Resources definitions.
//
// Automatically generated with:
// make resources


#ifndef PLAITS_RESOURCES_H_
#define PLAITS_RESOURCES_H_


#include "stmlib/stmlib.h"
#include "plaits/wavetable_pack.h"



namespace plaits {

typedef uint8_t ResourceId;

// Pass these factory bank handles to SixOpEngine::LoadUserData. In indexed
// mode the handles point to encoded records, not contiguous SysEx files.
extern const uint8_t* const fm_patches_table[];

extern const float* const lookup_table_table[];

extern const int16_t* const lookup_table_i16_table[];

extern const int32_t* const lookup_table_i32_table[];

extern const int8_t* const lookup_table_i8_table[];

extern const int16_t* const wavetables_table[];

#if FM1_SIX_OP_PACK_BANKS
void DecodeFactoryPatch(const uint8_t* bank, int index, uint8_t* syx);
#else
extern const uint8_t syx_bank_0[];
extern const uint8_t syx_bank_1[];
extern const uint8_t syx_bank_2[];
#endif
extern const float lut_sine[];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
#define FM1_PLAITS_SINE_PAIRS 1
#else
#define FM1_PLAITS_SINE_PAIRS 0
#endif
#if FM1_SIX_OP_SINE_SLOPE_TABLE
// Read-only once fm1_plaits_waves_init has run, before audio workers start.
#if FM1_PLAITS_SINE_PAIRS
extern float fm1_sine_pairs[1024];
struct FoldPair { float a, b_neg; };
extern FoldPair fold_main[513];
extern float fold_a[258];
extern float fold_b[513];
#else
extern float fm1_sine_slopes[512];
#endif
#if FM1_SIX_OP_SINE_SLOPE_TEST
extern uint32_t fm1_sine_slopes_test_enabled;
#endif
#endif
extern const float lut_fm_frequency_quantizer[];
extern const float lut_fold[];
extern const float lut_fold_2[];
extern const float lut_stiffness[];
extern const float lut_svf_shift[];
extern const float lut_4x_downsampler_fir[];
extern const int16_t lut_ws_inverse_tan[];
extern const int16_t lut_ws_inverse_sin[];
#if FM1_PLAITS_EXPAND_PITCH_AND_SHAPE
extern int16_t lut_ws_linear[257];
#else
extern const int16_t lut_ws_linear[];
#endif
extern const int16_t lut_ws_bump[];
extern const int16_t lut_ws_double_bump[];
extern const int8_t lut_lpc_excitation_pulse[];
#if FM1_PLAITS_PACK_WAVES
extern int16_t wav_integrated_waves[FM1_PLAITS_WAVE_SAMPLE_COUNT];
#else
extern const int16_t wav_integrated_waves[];
#endif
#define SYX_BANK_0 0
#define SYX_BANK_0_SIZE 4096
#define SYX_BANK_1 1
#define SYX_BANK_1_SIZE 4096
#define SYX_BANK_2 2
#define SYX_BANK_2_SIZE 4096
#define LUT_SINE 0
#define LUT_SINE_SIZE 641
#define LUT_FM_FREQUENCY_QUANTIZER 1
#define LUT_FM_FREQUENCY_QUANTIZER_SIZE 130
#define LUT_FOLD 2
#define LUT_FOLD_SIZE 516
#define LUT_FOLD_2 3
#define LUT_FOLD_2_SIZE 516
#define LUT_STIFFNESS 4
#define LUT_STIFFNESS_SIZE 65
#define LUT_SVF_SHIFT 5
// String is the sole reader. Its cutoff reaches 128 semitones at
// infinite decay. Interpolation also reads the following sample.
#if FM1_PLAITS_EXPAND_PITCH_AND_SHAPE || \
    (defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM)
#define LUT_SVF_SHIFT_SIZE 130
#else
#define LUT_SVF_SHIFT_SIZE 257
#endif
#define LUT_4X_DOWNSAMPLER_FIR 6
#define LUT_4X_DOWNSAMPLER_FIR_SIZE 4
#define LUT_WS_INVERSE_TAN 0
#define LUT_WS_INVERSE_TAN_SIZE 257
#define LUT_WS_INVERSE_SIN 1
#define LUT_WS_INVERSE_SIN_SIZE 257
#define LUT_WS_LINEAR 2
#define LUT_WS_LINEAR_SIZE 257
#define LUT_WS_BUMP 3
#define LUT_WS_BUMP_SIZE 257
#define LUT_WS_DOUBLE_BUMP 4
#define LUT_WS_DOUBLE_BUMP_SIZE 257
#define LUT_WS_DOUBLE_BUMP_SENTINEL 5
#define LUT_WS_DOUBLE_BUMP_SENTINEL_SIZE 257
#define LUT_LPC_EXCITATION_PULSE 0
#define LUT_LPC_EXCITATION_PULSE_SIZE 640
#define WAV_INTEGRATED_WAVES 0
#define WAV_INTEGRATED_WAVES_SIZE 25344

}  // namespace plaits

#endif  // PLAITS_RESOURCES_H_
