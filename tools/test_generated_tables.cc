// SPDX-License-Identifier: MIT
// Compare the device representation with the uncompressed scalar lookups.
#include <cstdio>
#include <cstdlib>
#include "plaits/resources.h"
#include "stmlib/dsp/units.h"

using namespace plaits;

static void Write(float a, float b) {
  const float pair[] = {a, b};
  std::fwrite(pair, sizeof(float), 2, stdout);
}

#if !FM1_PLAITS_SINE_PAIRS
static void ReferenceFold(const float* x) {
  // Double the coefficients of the original four-point Hermite stencil.
  const float c = (x[2] - x[0]) * 0.5f;
  const float v = x[1] - x[2];
  const float w = c + v;
  const float a = w + v + (x[3] - x[1]) * 0.5f;
  Write(2.0f * a, 2.0f * (w + a));
}
#endif

int main() {
#if FM1_PLAITS_PACK_WAVES
  // A failed checksum prevents startup. Compare the rebuilt bank with the
  // original samples too, including the four wraparound samples per wave.
  uint32_t crc;
  if (!fm1_plaits_waves_init(&crc)) return 1;
#endif
  std::fwrite(wav_integrated_waves, sizeof(int16_t),
              FM1_PLAITS_WAVE_SAMPLE_COUNT, stdout);
  std::fwrite(lut_sine, sizeof(float), LUT_SINE_SIZE, stdout);
  std::fwrite(lut_svf_shift, sizeof(float), 130, stdout);
  std::fwrite(stmlib::lut_pitch_ratio_high, sizeof(float), 257, stdout);
  std::fwrite(stmlib::lut_pitch_ratio_low, sizeof(float), 257, stdout);
  std::fwrite(lut_ws_linear, sizeof(int16_t), 257, stdout);
#if FM1_PLAITS_SINE_PAIRS
  if (reinterpret_cast<uintptr_t>(fm1_sine_pairs) % 4096) return 2;
  std::fwrite(fm1_sine_pairs, sizeof(float), 1024, stdout);
  for (int i = 0; i <= 512; ++i) {
    Write(fold_main[i].a, fold_main[i].b_neg);
    Write(fold_a[(std::abs(4 * i - 1018) - 2) / 4], fold_b[i]);
  }
#else
  for (int i = 0; i < 512; ++i) {
    Write(lut_sine[i], (lut_sine[i + 1] - lut_sine[i]) / 4294967296.0f);
  }
  for (int i = 0; i <= 512; ++i) {
    ReferenceFold(lut_fold + i);
    ReferenceFold(lut_fold_2 + i);
  }
#endif
  return std::ferror(stdout) || std::fflush(stdout);
}
