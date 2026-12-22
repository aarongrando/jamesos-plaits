/* SPDX-License-Identifier: GPL-3.0-only
 * OSC MIX on the six-operator banks (models 2 to 4). Their engine writes one
 * signal to both outputs, so the mix must not change what is heard: any mix
 * above 0 gives the samples of a steady mix of 126, and a mix of 0, which is
 * not scaled by 32767/32768, is at most one step away. */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "plaits_c_api.h"
#include "plaits/wavetable_pack.h"

namespace {

const uint32_t kCalls = 360;

uint16_t Mix(uint32_t osc_mix) {  // As the firmware scales 0 to 127.
  return static_cast<uint16_t>(osc_mix * 258u + (osc_mix == 127u));
}

struct Case {
  const char* name;
  uint32_t (*mix)(uint32_t call);
};

const Case kCases[] = {
  {"held at 127", [](uint32_t) { return 127u; }},
  {"126 to 127 and back", [](uint32_t c) { return 126u + (c / 20u) % 2u; }},
  {"126 and 127 on alternate calls", [](uint32_t c) { return 126u + c % 2u; }},
  {"64 to 127 and back", [](uint32_t c) { return (c / 7u) % 2u ? 127u : 64u; }},
  {"0 to 127 and back", [](uint32_t c) { return (c / 9u) % 2u ? 127u : 0u; }},
  {"0 to 1 and back", [](uint32_t c) { return (c / 9u) % 2u; }},
  {"0 to 127 in steps of one", [](uint32_t c) {
    return c % 254u < 127u ? c % 254u : 254u - c % 254u; }},
};

std::vector<int16_t> Render(uint32_t model, uint16_t harmonics, uint32_t frames,
                            uint32_t (*mix)(uint32_t)) {
  alignas(8) static uint8_t state[PLAITS_STATE_BYTES];
  std::vector<int16_t> pcm(kCalls * frames);
  plaits_state_init(state, 0x2468aceu);
  for (uint32_t call = 0; call < kCalls; ++call) {
    const int32_t pitch = (45 + call / 60 * 5) * 128;
    if (call % 120u == 0u || call == 150u)
      plaits_note_on(state, model, pitch, 16000, 12000, harmonics, 100);
    if (call % 120u == 80u) plaits_note_off(state, 128);
    plaits_render(state, model, pitch, 16000, 12000, harmonics, Mix(mix(call)),
                  &pcm[call * frames], frames);
  }
  return pcm;
}

}  // namespace

int main() {
  uint32_t crc;
  if (!fm1_plaits_waves_init(&crc)) return 2;  // The sine table, too.
  const uint32_t sizes[] = {256u, 32u, 64u, 24u, 5u};  // 256: the instruments.
  int failed = 0;
  for (const Case& test : kCases) {
    uint32_t wrong = 0, silent = 0, renders = 0;
    int peak = 0;
    for (uint32_t model = 2; model <= 4; ++model) {
      for (uint32_t patch = 0; patch < 32; patch += 5) {
        for (uint32_t frames : sizes) {
          const uint16_t harmonics = static_cast<uint16_t>(patch * 32767u / 31u);
          const std::vector<int16_t> expected =
              Render(model, harmonics, frames, [](uint32_t) { return 126u; });
          const std::vector<int16_t> got =
              Render(model, harmonics, frames, test.mix);
          bool sound = false, reference_sound = false;
          for (size_t i = 0; i < got.size(); ++i) {
            const int off = std::abs(got[i] - expected[i]);
            const int allowed = test.mix(i / frames) ? 0 : 1;
            wrong += off > allowed;
            if (off > peak) peak = off;
            sound |= got[i] != 0;
            reference_sound |= expected[i] != 0;
          }
          if (!reference_sound) {
            std::printf("the reference is silent: model %u patch %u, %u frames\n",
                        model, patch, frames);
            return 2;
          }
          silent += !sound;
          ++renders;
        }
      }
    }
    std::printf("%s %s: %u wrong samples, peak difference %d, %u of %u renders silent\n",
                wrong ? "FAIL" : "ok  ", test.name, wrong, peak, silent, renders);
    failed |= wrong != 0;
  }
  return failed;
}
