// SPDX-License-Identifier: MIT
// Build twice with compare_original.py. The reference emits samples and
// JamesOS compares them from sample zero, without realignment or gain fitting.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

#include "plaits/dsp/voice.h"
#include "plaits/resources.h"
#include "stmlib/utils/random.h"
#ifndef PLAITS_ORIGINAL
#include "plaits_c_api.h"
#else
#define PLAITS_COMPARE_EMIT
#endif

namespace {
using namespace plaits;

constexpr unsigned kSeed = 0x21c0ffee;
constexpr int kMaxRequest = 256;
constexpr int kSamples = 27648;  // Includes the benchmark's 3072 warmup frames.
constexpr int kJumpSamples = 98304;
alignas(16) unsigned char storage[65536];
alignas(16) unsigned char arena[16384];

template<typename T, size_t n>
constexpr int Length(const T (&)[n]) { return n; }

template<typename T>
Engine* Place() {
  static_assert(sizeof(T) <= sizeof(storage), "engine storage");
  return new (storage) T;
}

Engine* (*const engines[])() = {
  Place<VirtualAnalogVCFEngine>, Place<PhaseDistortionEngine>,
  Place<SixOpEngine>, Place<SixOpEngine>, Place<SixOpEngine>,
  Place<WaveTerrainEngine>, Place<StringMachineEngine>, Place<ChiptuneEngine>,
  Place<VirtualAnalogEngine>, Place<WaveshapingEngine>, Place<FMEngine>,
  Place<GrainEngine>, Place<AdditiveEngine>, Place<WavetableEngine>,
  Place<ChordEngine>, Place<SpeechEngine>, Place<SwarmEngine>, Place<NoiseEngine>,
  Place<ParticleEngine>, Place<StringEngine>, Place<ModalEngine>,
  Place<BassDrumEngine>, Place<SnareDrumEngine>, Place<HiHatEngine>
};
constexpr int kModels = Length(engines);
static_assert(kModels == 24, "include all Plaits models");

struct Comparison {
  double peak = 0;
  bool failed = false;
  size_t count = 0;
  size_t different = 0;

  template<typename T>
  void Check(const T* samples, int n, double scale, int model, int scene,
             int start, const char* channel, bool fm_entry = false) {
#ifdef PLAITS_COMPARE_EMIT
    if (std::fwrite(samples, sizeof(T), n, stdout) != size_t(n)) std::exit(2);
#else
    T expected[kMaxRequest];
    if (std::fread(expected, sizeof(T), n, stdin) != size_t(n)) {
      std::fprintf(stderr, "Incomplete reference stream at engine %d\n", model);
      std::exit(2);
    }
    count += n;
    for (int i = 0; i < n; ++i) {
      const double error = std::abs(double(samples[i]) - expected[i]) * scale;
      const bool identical = std::memcmp(samples + i, expected + i, sizeof(T)) == 0;
      different += !identical;
#ifdef PLAITS_COMPARE_EXACT
      const bool matches = identical && std::isfinite(error);
#else
      const bool matches = error <= 1.0;
#endif
      if (!matches && !fm_entry && !failed) {
        std::fprintf(stderr,
            "Engine %d scene %d %s sample %d expected %.9g, got %.9g\n",
            model, scene, channel, start + i, double(expected[i]), double(samples[i]));
        failed = true;
      }
      peak = std::max(peak, error);
    }
#endif
  }
};

float Tri(int x, int period) {
  const float t = float(x % period) / float(period / 2);
  return t < 1.0f ? t : 2.0f - t;
}

// The first two patterns are the 44.1 kHz timing workload. The others
// exercise phase resets, slowly decaying filters and jumps between extremes.
// Intervals are in 12-frame blocks. Seeds make the failures reproducible.
struct Pattern {
  int interval;
  int retrigger;
  uint32_t seed;
};
constexpr Pattern patterns[] = {
  {1, 256, 0}, {1, 256, 0}, {84, 229, 1023}, {512, 229, 0},
  {13, 229, 4894}, {52, 229, 1504}, {201, 1051, 4719}, {1023, 1051, 3008},
  {512, 1051, 12423}, {201, 1051, 6785}
};

void Controls(int model, int scene, int block, uint32_t& rng, EngineParameters& p) {
  p.accent = 0.8f;
  if (scene == 0) {
    p.note = 48;
    p.timbre = p.harmonics = p.morph = 0.5f;
    return;
  }
  if (scene == 1) {
    p.harmonics = 0.015f + 0.97f * Tri(block, 512);
    p.timbre = 0.02f + 0.94f * Tri(3 * block + 53, 1024);
    p.morph = 0.03f + 0.94f * Tri(5 * block + 113, 2048);
    p.note = 36.0f + 48.0f * Tri(block, 2048);
  } else {
    const auto random = [&]() {
      rng = 1664525u * rng + 1013904223u;
      return float(rng >> 8) * (1.0f / 16777216.0f);
    };
    p.note = scene < 4 ? 30.0f + 60.0f * random() : 23.0f + 76.0f * random();
    p.timbre = random();
    p.harmonics = random();
    p.morph = random();
    if (scene >= 4) p.accent = random();
    // The two pitch-limit regressions drew Morph before Harmonics.
    if (scene >= 8) std::swap(p.harmonics, p.morph);
    if (scene == 8) {
      // The wavetable differentiator in Chord is sensitive to the order
      // of subtractions when its gain jumps between pitch extremes.
      p.note = block & 512 ? 0 : 120;
    } else if (scene >= 6) {
      const int step = block / patterns[scene].interval;
      p.note = scene == 9 ? step * 53 % 121 : 24 + (step * 7 % 6) * 12;
      p.timbre = p.timbre > 0.5f ? 0.999f : 0.001f;
      p.morph = p.morph > 0.5f ? 0.999f : 0.001f;
      p.harmonics = p.harmonics > 0.5f ? 0.999f : 0.001f;
    }
    if (scene == 3) {
      p.note = 36 + ((block / 512) % 6) * 9;
      p.harmonics = block & 512 ? 0.99f : 0.01f;
      p.timbre = block & 1024 ? 0.99f : 0.01f;
      p.morph = block & 2048 ? 0.99f : 0.01f;
    }
    // Stay within the original terrain tables. Jump between words and
    // phonemes only on a new onset, when the frame index is reset.
    if (model == 5) {
      p.timbre *= 0.6f;
      p.morph = 0.15f + 0.7f * p.morph;
    }
    if (model == 15 && scene != 3) {
      p.harmonics = 0.15f + p.harmonics * 0.14f;
    }
  }
  if (model == 13) {
    p.harmonics = 0.1f + 0.72f * p.harmonics;
    p.timbre *= 0.8f;
    p.morph *= 0.8f;
  }
}

enum class Outputs { Both, Main, Alternate };

// Two low String notes make the bridge read across the delay-line wrap.
// The second strike lands just before the next write to the top of the line.
// The hi-hat cases let the filter decay to subnormals while the envelope is
// still open. At full noisiness the second hat waits for a noise draw.
struct TailCase {
  int model, blocks, change;
  float note, next_note, timbre, morph, accent;
};

constexpr TailCase tails[] = {
  {19, 573, 338, 28.855837f, 28.883276f, 0.87790513f, 0.99623215f, 0.06716012f},
  {19, 573, 338, 28.870089f, 28.870089f, 0.9809233f, 0.99125063f, 0.2690956f},
  {23, 28, 2, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f},
  {23, 8192, 2, -119.0f, -119.0f, 1.0f, 1.0f, 1.0f}
};

void CheckTail(Engine& engine, const TailCase& test, int scene, Comparison& result) {
  EngineParameters p = {};
  p.timbre = test.timbre;
  p.morph = test.morph;
  p.accent = test.accent;
  bool enveloped = false;
  for (int b = 0; b < test.blocks; ++b) {
    p.note = b < test.change ? test.note : test.next_note;
    p.harmonics = test.model == 19 ? 0.0f : b < test.change ? 0.5f : 1.0f;
    p.trigger = TRIGGER_LOW;
    if (b == 0 || (test.model == 19 && b == test.change)) {
      p.trigger = TRIGGER_RISING_EDGE;
    }
    if (test.model == 23 && b == 0) p.trigger |= TRIGGER_HIGH;
    float out[kBlockSize] = {}, aux[kBlockSize] = {};
    engine.Render(p, out, aux, kBlockSize, &enveloped);
    result.Check(out, kBlockSize, 32768, test.model, scene, b * kBlockSize, "tail OUT");
    result.Check(aux, kBlockSize, 32768, test.model, scene, b * kBlockSize, "tail AUX");
  }
}

// A direct engine call can be longer than a firmware render run. At low
// pitches the rounded phase can wrap before the predicted end of a ramp.
// Compare both channels through the wrap and into the following block.
void CheckLongWavefolder(Comparison& result) {
  constexpr int frames = 32768;
  static float out[frames], aux[frames];
  int scene = Length(patterns) + Length(tails);
  for (int note : {-36, -24, -12, 0}) {
    WaveshapingEngine engine;
    stmlib::BufferAllocator allocator(arena, sizeof(arena));
    engine.Init(&allocator);
    EngineParameters p = {};
    p.note = note;
    p.timbre = 0.375f;
    p.harmonics = 0.5f;
    bool enveloped = false;
    int start = 0;
    for (int n : {12, 12, 12, 12, 12, 12, frames, 24}) {
      engine.Render(p, out, aux, n, &enveloped);
      for (int i = 0; i < n; i += kMaxRequest) {
        const int count = std::min(n - i, kMaxRequest);
        result.Check(out + i, count, 32768, 9, scene, start + i, "long OUT");
        result.Check(aux + i, count, 32768, 9, scene, start + i, "long AUX");
      }
      start += n;
    }
    ++scene;
  }
}

void CheckEngine(int model, int scene, Outputs outputs, Comparison& result,
                 const TailCase* tail = nullptr) {
  std::memset(storage, 0, sizeof(storage));
  std::memset(arena, 0, sizeof(arena));
  stmlib::Random::Seed(kSeed);
  stmlib::BufferAllocator allocator(arena, sizeof(arena));
  Engine* e = engines[model]();
  e->Init(&allocator);
  e->LoadUserData(model >= 2 && model <= 4 ? fm_patches_table[model - 2] : nullptr);
  e->Reset();
  if (tail) {
    CheckTail(*e, *tail, scene, result);
    return;
  }
  bool enveloped = false;
  EngineParameters p = {};
  // Include direct swaps as well as returns to both channels. The original
  // always runs both. Compare every sample the caller would actually read.
  constexpr uint8_t out_only = 2, aux_only = 1;
  constexpr uint8_t masks[] = {0, out_only, 0, aux_only, 0,
                               out_only, aux_only, out_only, 0};
#ifndef PLAITS_ORIGINAL
  static_assert(ENGINE_SKIP_AUX == out_only && ENGINE_SKIP_OUT == aux_only,
                "unexpected engine output masks");
#endif
  const Pattern& pattern = patterns[scene];
  uint32_t rng = pattern.seed;
  const int period = model == 15 && scene == 3
      ? pattern.interval : pattern.retrigger;
  const int gate = scene < 2 ? 64 : 100;
  const int frames = scene < 2 ? kSamples : kJumpSamples;
  for (int t = 0; t < frames; t += kBlockSize) {
    const int b = t / kBlockSize;
    if (b % pattern.interval == 0) Controls(model, scene, b, rng, p);
    const uint8_t skip = outputs == Outputs::Alternate
        ? masks[(b / 13) % Length(masks)] : outputs == Outputs::Main ? out_only : 0;
#ifndef PLAITS_ORIGINAL
    p.suspend = skip & ~p.skip;
    p.resume = p.skip & ~skip;
    p.skip = skip;
#endif
    const int phase = b % period;
    p.trigger = phase < gate ? TRIGGER_HIGH : TRIGGER_LOW;
    if (!phase) p.trigger |= TRIGGER_RISING_EDGE;
    float out[kBlockSize] = {}, aux[kBlockSize] = {};
    e->Render(p, out, aux, kBlockSize, &enveloped);
    if (skip != aux_only) {
      result.Check(out, kBlockSize, 32768, model, scene, t,
          outputs == Outputs::Alternate ? "switch OUT" :
          outputs == Outputs::Main ? "OUT only" : "OUT");
    }
    if (skip != out_only) {
      result.Check(aux, kBlockSize, 32768, model, scene, t,
          outputs == Outputs::Alternate ? "switch AUX" : "AUX");
    }
  }
}

// Read a new set of controls once per request. Any samples left over from
// the last 12-frame block need the new mix, but the old synthesis controls.
constexpr int kSwitchMix = -1;
constexpr int kVaryMixAndVelocity = -2;
enum Exercise {
  kNormal, kExtremes, kRetrigger, kRevisit, kChangeBank, kRamp, kSplit
};
struct VoiceCase {
  int pattern;
  int frames;
  int mix;
  Exercise exercise = kNormal;
};
constexpr VoiceCase voices[] = {
  {0, 256, 16384}, {1, 256, 16384}, {2, 256, 16384}, {3, 256, 16384},
  {0, 256, 0}, {1, 256, 0}, {0, 256, 32767}, {1, 256, 32767},
  {0, 256, kSwitchMix}, {1, 256, kSwitchMix},
  {3, 12, kVaryMixAndVelocity}, {3, 37, kVaryMixAndVelocity},
  {1, 5, kVaryMixAndVelocity}, {0, 256, 16384, kExtremes},
  {0, 37, kSwitchMix, kRetrigger}, {0, 37, kSwitchMix, kRevisit},
  {1, 37, kSwitchMix, kChangeBank}, {4, 37, 32767, kRamp},
  {1, 0, kVaryMixAndVelocity, kSplit}
};

// First visit the eight knob corners at a fixed pitch, then exercise
// the note limits with centred knobs. Stay within the original tables.
void Extremes(int model, int step, EngineParameters& p) {
  const int notes[] = {0, 12, 120, 127, 6, 108, 115, 24};
  if (step < 8) {
    p.timbre = step & 1 ? 1.0f : 0.0f;
    p.harmonics = step & 2 ? 1.0f : 0.0f;
    p.morph = step & 4 ? 1.0f : 0.0f;
    if (model == 5) {
      p.timbre *= 0.6f;
      p.morph = 0.15f + 0.7f * p.morph;
    } else if (model == 13) {
      p.harmonics = 0.1f + 0.72f * p.harmonics;
      p.timbre *= 0.8f;
      p.morph *= 0.8f;
    }
  } else {
    p.note = notes[step - 8];
  }
  if (model == 15) p.harmonics = 0.0f;
}

void CheckVoice(int model, int scene, Comparison& result) {
  const VoiceCase& v = voices[scene];
  if (v.exercise == kChangeBank && (model < 2 || model > 4)) return;
  if (v.exercise == kRamp && model != 5 && model != 21) return;
  int frames = v.frames;
  std::memset(storage, 0, sizeof(storage));
#ifdef PLAITS_ORIGINAL
  static_assert(sizeof(Voice) <= sizeof(storage), "voice storage");
  std::memset(arena, 0, sizeof(arena));
  stmlib::Random::Seed(kSeed);
  stmlib::BufferAllocator allocator(arena, sizeof(arena));
  Voice* voice = new (storage) Voice;
  voice->Init(&allocator);
  Voice::Frame queue[kMaxRequest + kBlockSize];
  int queued = 0;
  Patch patch = {};
  patch.decay = 0.5f;
  Modulations mod = {};
  mod.trigger_patched = mod.level_patched = true;
  bool gate_high = false;
  bool low_pending = false;
#else
  static_assert(PLAITS_STATE_BYTES <= sizeof(storage), "voice storage");
  plaits_state_init(storage, kSeed);
  plaits_prepare_model(storage, model);
#endif
  EngineParameters p = {};
  uint32_t rng = 1023;
  int velocity = 102;
  for (int t = 0, request = 0; t < kJumpSamples; t += frames, ++request) {
    if (v.exercise == kSplit) {
      // Cross the 12-frame boundaries with short and long requests.
      // Read some of each queued tail under a different mix.
      const int sizes[] = {
        1, 11, 12, 13, 47, 48, 49, 256, 5, 60, 73, 128, 95, 193, 2, 255, 37
      };
      frames = sizes[request % Length(sizes)];
    }
    if (t + frames > kJumpSamples) break;
    const bool retrigger = v.exercise == kRetrigger || v.exercise == kRevisit ||
        v.exercise == kRamp || v.exercise == kSplit;
    const int phase = request % (retrigger ? 24 : 12);
    const bool on = !phase || (retrigger && (phase == 6 || phase == 9));
    const bool off = phase == (retrigger ? 14 : 3);
    int engine = model;
    int prewarm = -1;
    if (v.exercise == kRevisit) {
      // The original Wavefolder and VCF leave the arena untouched. This
      // exercises the return to every model without feeding bytes left
      // by another engine into the six-operator accumulation buffer.
      const int other = model == 9 ? 0 : 9;
      if ((request / 17) % 2) engine = other;
      if (request % 17 == 0 && (request / 34) % 2) prewarm = engine;
      // A speculative selection that never renders must leave the
      // playing model and the unread part of its block alone.
      if (request % 34 == 8) prewarm = other;
    } else if (v.exercise == kChangeBank) {
      // Visit all six directed transitions, both with and without prewarming.
      const int offsets[] = {0, 1, 2, 0, 2, 1};
      const int change = request / 17;
      engine = 2 + (model - 2 + offsets[change % Length(offsets)]) % 3;
      if (request % 17 == 0 && (change / Length(offsets)) % 2) prewarm = engine;
    }
    const int pattern = v.pattern;
    if (v.exercise == kRamp) {
      if (model == 5) {
        // The built-in terrain ramp can stop just above its target. Return
        // from Wavefolder without clamping that last rounded value.
        if ((request / 9) % 2) engine = 9;
        p.note = 48.0f;
        p.timbre = 0.25f;
        p.morph = 0.5f;
        p.harmonics = (request / 3) % 2 ? 0.25f : 1.0f;
      } else if (request % 3 == 0) {
        // A kick's trigger holds the phase before pitch starts moving.
        // Split the ramp over requests and hear the synthetic side alone.
        Controls(model, pattern, request, rng, p);
      }
    } else if (pattern < 2) {
      Controls(model, pattern, t / kBlockSize, rng, p);
      if (v.exercise == kExtremes) Extremes(model, (request / 12) % 16, p);
      if (v.exercise == kSplit && model == 15) {
        // Sweep through phonemes and words in order. Returning to phonemes
        // mid-word can index past the end of the original phoneme table.
        p.harmonics = static_cast<float>(t) / kJumpSamples;
      }
      if (v.exercise == kSplit && model == 18) {
        // Alternate dense clusters of impulses with long, quiet runs.
        p.timbre = (request / 8) & 1 ? 1.0f : 0.0f;
      }
    } else if (on) {
      Controls(model, pattern, (request / 12) * 512, rng, p);
    }
    const int note = int(p.note * 128.0f);
    const int timbre = int(p.timbre * 32767.0f);
    const int morph = int(p.morph * 32767.0f);
    const int harmonics = int(p.harmonics * 32767.0f);
    int mix = v.mix;
    if (v.mix == kSwitchMix) {
      const int mixes[] = {0, 32767, 16384};
      mix = mixes[(request / 7) % 3];
    } else if (v.mix == kVaryMixAndVelocity) {
      // The voice adapter receives velocity on note-on only.
      if (on) velocity = 1 + (request / 12 * 41) % 127;
      mix = (request * 1327) % 32768;
      if (request % 9 == 0) mix = 0;
      if (request % 9 == 1) mix = 32767;
    }
    int16_t samples[kMaxRequest];
#ifdef PLAITS_ORIGINAL
    patch.engine = engine;
    if (on && mod.trigger > 0.0f) low_pending = true;
    if (on || off) gate_high = on;
    mod.level = velocity * (1.0f / 127.0f);
    patch.note = note * (1.0f / 128.0f);
    patch.timbre = timbre * (1.0f / 32767.0f);
    patch.morph = morph * (1.0f / 32767.0f);
    patch.harmonics = harmonics * (1.0f / 32767.0f);
    while (queued < frames) {
      // A retrigger inserts one low block, even on a split request.
      mod.trigger = gate_high && !low_pending ? 1.0f : 0.0f;
      low_pending = false;
      voice->Render(patch, mod, queue + queued, kBlockSize);
      queued += kBlockSize;
    }
    for (int i = 0; i < frames; ++i) {
      const int out = queue[i].out;
      samples[i] = mix ? (out * (32767 - mix) + queue[i].aux * mix) >> 15 : out;
    }
    queued -= frames;
    std::memmove(queue, queue + frames, queued * sizeof(*queue));
#else
    if (prewarm >= 0) plaits_prepare_model(storage, prewarm);
    if (on) {
      plaits_note_on(storage, engine, note, timbre, morph, harmonics, velocity);
    }
    if (off) plaits_note_off(storage, 128);
    plaits_render(storage, engine, note, timbre, morph, harmonics, mix, samples, frames);
#endif
    result.Check(samples, frames, 1, model, scene, t, "voice");
  }
}

// Play A, B, then A again on one voice. An odd number of blocks exercises
// both halves of the staggered six-operator render. Start each visit with
// a fresh strike, or keep one note held through the entire round trip.
void CheckRoundTrip(int model, int via, bool held, bool shared, Comparison& result,
                    bool audit = false) {
  std::memset(storage, 0, sizeof(storage));
#ifdef PLAITS_ORIGINAL
  std::memset(arena, 0, sizeof(arena));
  stmlib::Random::Seed(kSeed);
  stmlib::BufferAllocator allocator(arena, sizeof(arena));
  Voice* voice = new (storage) Voice;
  voice->Init(&allocator);
  Patch patch = {};
  patch.decay = 0.5f;
  patch.note = 48;
  patch.timbre = patch.morph = 16384 * (1.0f / 32767.0f);
  patch.harmonics = 13107 * (1.0f / 32767.0f);
  Modulations mod = {};
  mod.level = 102 * (1.0f / 127.0f);
  mod.trigger_patched = mod.level_patched = true;

  // In Plaits 1.2 SixOpEngine::Init places the accumulator immediately
  // after four scratch blocks. Other engines can overwrite it with delay
  // data or even pointers. Preserve just the queued FM block in this
  // test. The shared-buffer diagnostic leaves the arena untouched.
  unsigned char* accumulator = arena + 4 * kMaxBlockSize * sizeof(float);
  unsigned char tail[kBlockSize * sizeof(float)] = {};
#else
  plaits_state_init(storage, kSeed);
  plaits_prepare_model(storage, model);
#endif
  constexpr int blocks[] = {93, 141, 222};
  int t = 0;
  for (int visit = 0; visit < 3; ++visit) {
    const int engine = visit == 1 ? via : model;
    for (int b = 0; b < blocks[visit]; ++b) {
      int16_t samples[kBlockSize];
#ifdef PLAITS_ORIGINAL
      patch.engine = engine;
      mod.trigger = held || b % 48 < 30;
      const bool fm = !shared && engine >= 2 && engine <= 4;
      if (fm) std::memcpy(accumulator, tail, sizeof(tail));
      Voice::Frame frames[kBlockSize];
      voice->Render(patch, mod, frames, kBlockSize);
      if (fm) std::memcpy(tail, accumulator, sizeof(tail));
      for (size_t i = 0; i < kBlockSize; ++i) samples[i] = frames[i].out;
#else
      if (held ? !t : b % 48 == 0) {
        plaits_note_on(storage, engine, 48 * 128, 16384, 16384, 13107, 102);
      }
      if (!held && b % 48 == 30) plaits_note_off(storage, 128);
      plaits_render(storage, engine, 48 * 128, 16384, 16384, 13107, 0,
                    samples, kBlockSize);
#endif
      // Only the independent second pass may count a difference here.
      // The first pass checks these same frames against the saved queue.
      const int previous = visit == 1 ? model : via;
      const bool entry = audit && visit && !b && engine >= 2 && engine <= 4 &&
          (previous < 2 || previous > 4);
      result.Check(samples, kBlockSize, 1, model, via, t,
                   held ? "held round trip" : "retriggered round trip", entry);
      t += kBlockSize;
    }
  }
}

int AuditSwitches() {
  Comparison cmp;
  int changed = 0;
  for (int model = 0; model < kModels; ++model) {
    for (int via = 0; via < kModels; ++via) {
      for (int held = 0; held < 2; ++held) {
        const size_t before = cmp.different;
        CheckRoundTrip(model, via, held, true, cmp, true);
        changed += cmp.different != before;
      }
    }
  }
#ifndef PLAITS_COMPARE_EMIT
  if (std::getchar() != EOF || std::ferror(stdin)) return 2;
  std::printf("Original shared FM buffer: %zu/%zu samples differed in %d/%d round trips.\n",
              cmp.different, cmp.count, changed, 2 * kModels * kModels);
  if (!cmp.failed) {
    std::puts("Every difference was within the first block entering FM from another model.");
  }
#endif
  return cmp.failed;
}
}  // namespace

int main(int argc, char** argv) {
  const bool shared = argc == 2 && !std::strcmp(argv[1], "--shared-fm-buffer");
#ifndef PLAITS_ORIGINAL
  if (!fm1_plaits_waves_init(nullptr)) return 2;
#endif
  if (argc == 2 && !std::strcmp(argv[1], "--audit-fm-switches")) return AuditSwitches();
#ifndef PLAITS_COMPARE_EMIT
#ifdef PLAITS_COMPARE_EXACT
  std::puts(shared ? "Bit comparison with the original shared FM buffer."
                   : "Bit comparison with each voice's FM queue preserved.");
#else
  std::puts(shared ? "Round trips use the original shared FM buffer."
                   : "Round trips preserve the original voice's own FM tail.");
#endif
  std::puts("Peaks in 16-bit steps. Counts show samples with different bits.");
  std::puts("Engine   OUT/AUX peak   Voice peak   Round-trip peak"
            "    OUT/AUX diffs   Voice diffs   Round-trip diffs");
#endif
  int failed = 0;
  size_t raw_count = 0, voice_count = 0, switch_count = 0;
  for (int model = 0; model < kModels; ++model) {
    Comparison engine, voice, switches;
    for (int scene = 0; scene < Length(patterns); ++scene) {
      CheckEngine(model, scene, Outputs::Both, engine);
      if (scene < 2) {
        CheckEngine(model, scene, Outputs::Main, engine);
        CheckEngine(model, scene, Outputs::Alternate, engine);
      }
    }
    for (int i = 0; i < Length(tails); ++i) {
      if (model == tails[i].model) {
        CheckEngine(model, Length(patterns) + i, Outputs::Both, engine, &tails[i]);
      }
    }
    if (model == 9) CheckLongWavefolder(engine);
    for (int scene = 0; scene < Length(voices); ++scene) {
      CheckVoice(model, scene, voice);
    }
    for (int via = 0; via < kModels; ++via) {
      CheckRoundTrip(model, via, false, shared, switches);
      CheckRoundTrip(model, via, true, shared, switches);
    }
#ifndef PLAITS_COMPARE_EMIT
    std::printf("%6d %14.6g %12.0f %17.0f %16zu %13zu %18zu\n",
                model, engine.peak, voice.peak, switches.peak,
                engine.different, voice.different, switches.different);
    failed += engine.failed || voice.failed || switches.failed;
    raw_count += engine.count;
    voice_count += voice.count;
    switch_count += switches.count;
#endif
  }
#ifndef PLAITS_COMPARE_EMIT
  if (std::getchar() != EOF || std::ferror(stdin)) return 2;
  std::printf("Compared %zu raw OUT/AUX, %zu voice and %zu round-trip samples.\n",
              raw_count, voice_count, switch_count);
#ifdef PLAITS_COMPARE_EXACT
  std::printf("%d/%d engines bit identical on every sample\n",
              kModels - failed, kModels);
#else
  std::printf("%d/%d engines within one step on every sample\n",
              kModels - failed, kModels);
#endif
#endif
  return failed != 0;
}
