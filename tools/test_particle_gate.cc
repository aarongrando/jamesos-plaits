// SPDX-License-Identifier: MIT
// Compare a quiet run with the ordinary two-filter path, then strike AUX
// again. An unchanged 16-bit sample alone says little about the next note.
#include "plaits/dsp/fx/output_gate.h"

#include <cstdio>
#include <cstring>

namespace {

constexpr size_t kFrames = 48;

bool CheckRun(float frequency, int mix, float strike) {
  plaits::OutputGate normal = {};
  normal.Init();
  normal.set_frequency(frequency);
  normal.set_gain(0, -31223.5f, 1);
  normal.set_gain(1, -21600.0f, 1);
  float main[kFrames] = {};
  float aux[kFrames] = {};
  int16_t expected[kFrames], actual[kFrames];
  normal.Process<true>(main, aux, expected, 1, mix);
  plaits::OutputGate candidate = normal;
  for (int run = 0; run < 24; ++run) {
    for (size_t frame = 0; frame < kFrames; ++frame) {
      main[frame] = (int((frame * 73 + run) % 257) - 128) * 0.02f;
      aux[frame] = 0.0f;
    }
    // Start with zero state. Let the first impulse ring down, then switch
    // to AUX only for another impulse at the very end of a run.
    const bool quiet = run != 1 && run != 22;
    if (run == 1) aux[0] = strike;
    if (run == 22) aux[kFrames - 1] = 0.75f;
    const int weight = run < 22 ? mix : 32767;
    normal.Process<false>(main, aux, expected, kFrames, weight);
    candidate.ProcessParticles<kFrames>(main, aux, actual, weight, quiet);
    if (std::memcmp(actual, expected, sizeof(actual)) ||
        std::memcmp(&normal, &candidate, sizeof(normal))) {
      std::fprintf(stderr, "frequency %g mix %d impulse %g run %d\n",
                   frequency, mix, strike, run);
      return false;
    }
  }
  return true;
}

}  // namespace

int main() {
  const float frequencies[] = {0.003f, 0.063f, 0.245f, 0.303f};
  const float strikes[] = {0.0f, -0.0f, 1.0e-40f, -1.0e-30f, 0.00001f, 1.0f};
  const int mixes[] = {0, 1, 127, 16383, 16384, 32766, 32767};
  for (float frequency : frequencies)
    for (float strike : strikes)
      for (int mix : mixes)
        if (!CheckRun(frequency, mix, strike)) return 1;
  return 0;
}
