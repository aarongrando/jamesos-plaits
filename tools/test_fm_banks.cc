// SPDX-License-Identifier: MIT
// Emit all factory records and a deterministic stream for test_fm_banks.py.
#include <cstdio>
#include <cstring>

#include "plaits/dsp/engine2/six_op_engine.h"
#include "plaits/resources.h"
#include "stmlib/utils/random.h"

static plaits::SixOpEngine engine;
alignas(16) static uint8_t arena[8192];

int main() {
  uint32_t crc;
  if (!fm1_plaits_waves_init(&crc) || crc != 0x8e3e64cb) return 1;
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
