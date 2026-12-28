// SPDX-License-Identifier: MIT
// Emit all factory records and a deterministic stream for test_fm_banks.py.
#include <cstdio>
#include <cstring>

#include "plaits/dsp/engine2/six_op_engine.h"
#include "plaits/resources.h"
#include "stmlib/utils/random.h"

static plaits::SixOpEngine engine;
alignas(16) static uint8_t arena[8192];

// A long idle period followed by an unsynced external LFO can take the
// level outside the signed word range. At these two limits the fractional
// part rounds to zero. Saturating the integer exponent gives 1 and 1/2.
// The phase conversion saturates before the six-bit shift in SinePM.
static bool CheckExtremeModulation() {
  volatile float limit = 2147483648.0f;
  const uint32_t phase = 0x80000000u;
  return plaits::fm::Pow2Fast<2>(-limit) == 1.0f &&
      plaits::fm::Pow2Fast<2>(limit) == 0.5f &&
      plaits::SinePM(phase, -limit) == plaits::SinePhaseWord(phase) &&
      plaits::SinePM(phase, limit) == plaits::SinePhaseWord(phase - 64u);
}

// A grouped call must trigger once, render the last short block at its own
// size and preserve the delayed voice, guards and random sequence.
static bool CheckGroupedRenders() {
  using namespace plaits;
  alignas(16) static uint8_t storage[2][8192];
  static SixOpEngine engines[2];
  for (int i = 0; i < 2; ++i) {
    stmlib::BufferAllocator allocator(storage[i], sizeof(storage[i]));
    engines[i].Init(&allocator);
    engines[i].Reset();
  }
  stmlib::Random::Seed(0x01802abc);
  for (int bank = 0; bank < 3; ++bank) {
    for (auto& e : engines) e.LoadUserData(fm_patches_table[bank]);
    for (size_t n = 0; n <= kMaxRunSize; ++n) {
      EngineParameters p = {};
      p.trigger = n % 5 == 1 ? TRIGGER_HIGH | TRIGGER_RISING_EDGE :
          n % 5 ? TRIGGER_HIGH : TRIGGER_LOW;
      p.note = 32.0f + n % 59;
      p.harmonics = ((n * 13) % 32 + 0.5f) / (32.0f * 1.02f);
      p.timbre = (n % 61) / 60.0f;
      p.morph = (n % 35) / 34.0f;
      p.accent = (n % 29) / 28.0f;
      float audio[2][2][kMaxRunSize + 2];
      std::memset(audio, 0xdd, sizeof(audio));
      bool enveloped[2] = {};
      const uint32_t seed = stmlib::Random::state();
      p.in_blocks = true;
      engines[0].Render(p, audio[0][0] + 1, audio[0][1] + 1, n, &enveloped[0]);
      const uint32_t after = stmlib::Random::state();
      stmlib::Random::Seed(seed);
      p.in_blocks = false;
      for (size_t pos = 0; pos < n; pos += kBlockSize) {
        const size_t count = n - pos < kBlockSize ? n - pos : kBlockSize;
        engines[1].Render(p, audio[1][0] + 1 + pos, audio[1][1] + 1 + pos,
            count, &enveloped[1]);
        p.trigger &= ~TRIGGER_RISING_EDGE;
      }
      if (after != stmlib::Random::state() || enveloped[0] != enveloped[1] ||
          std::memcmp(audio[0], audio[1], sizeof(audio[0]))) {
        std::fprintf(stderr, "FM batch differs at bank %d, length %zu\n", bank, n);
        return false;
      }
    }
  }
  return true;
}

int main() {
  uint32_t crc;
  if (!fm1_plaits_waves_init(&crc) || crc != 0x8e3e64cb) return 1;
  if (!CheckExtremeModulation()) {
    std::fprintf(stderr, "Extreme FM modulation differs from R3\n");
    return 4;
  }
  if (!CheckGroupedRenders()) return 3;
  stmlib::BufferAllocator allocator(arena, sizeof(arena));
  engine.Init(&allocator);
  engine.Reset();
  stmlib::Random::Seed(0x12345678);
  for (int b = 0; b < 3; ++b) {
    const uint8_t* bank = plaits::fm_patches_table[b];
    for (int i = 0; i < 32; ++i) {
#if FM1_SIX_OP_PACK_BANKS
      uint8_t decoded[128];
      plaits::DecodeFactoryPatch(bank, i, decoded);
      const uint8_t* patch = decoded;
#else
      const uint8_t* patch = bank + 128 * i;
#endif
      if (std::fwrite(patch, 1, 128, stdout) != 128) return 2;
    }
  }

  // Reload the same bank, change banks with a live tail, visit all indices in
  // a non-sequential order twice and interleave an expiring external file.
  const int banks[] = {0, 1, 1, 2, -1, 0};
  for (int bank : banks) {
    if (bank < 0) {
      uint8_t external[4096];
      for (int i = 0; i < 4096; ++i) external[i] = (i * 13 + i / 128) % 64;
      engine.LoadUserData(external);
      std::memset(external, 0, sizeof(external));
    } else {
      engine.LoadUserData(plaits::fm_patches_table[bank]);
    }
    for (int i = 0; i < 64; ++i) {
      const int index = (i * 13 + 31) % 32;
      plaits::EngineParameters p = {};
      p.harmonics = (index + 0.5f) / (32.0f * 1.02f);
      p.accent = 0.8f;
      for (int block = 0; block < 48; ++block) {
        const int lengths[] = {12, 12, 12, 12, 1, 3, 7, 11};
        const int n = lengths[(block + i) % 8];
        p.trigger = block == 0 || block == 2 ? 5 : block < 20 ? 4 : 0;
        p.note = 36.0f + (i * 7 + block / 16) % 60;
        p.timbre = ((i * 19 + block * 3) % 128) / 127.0f;
        p.morph = ((i * 7 + block) % 128) / 127.0f;
        float output[12], aux[12];
        bool enveloped = false;
        engine.Render(p, output, aux, n, &enveloped);
        std::fwrite(output, sizeof(float), n, stdout);
        std::fwrite(aux, sizeof(float), n, stdout);
        const uint32_t state[] = {stmlib::Random::state(), enveloped};
        std::fwrite(state, sizeof(state), 1, stdout);
      }
    }
  }
  return std::fflush(stdout) || std::ferror(stdout);
}
