// Copyright 2021 Emilie Gillet.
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
// 6-operator FM synth.

#include "plaits/dsp/engine2/six_op_engine.h"

#include <algorithm>
#include <new>

#include "plaits/resources.h"

namespace plaits {

using namespace fm;
using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void FMVoice::Init(fm::Algorithms<6>* algorithms, float sample_rate) {
  voice_.Init(algorithms, sample_rate);
  lfo_.Init(sample_rate);
  
  parameters_.sustain = false;
  parameters_.gate = false;
  parameters_.note = 48.0f;
  parameters_.velocity = 0.5f;
  parameters_.brightness = 0.5f;
  parameters_.envelope_control = 0.5f;
  parameters_.pitch_mod = 0.0f;
  parameters_.amp_mod = 0.0f;
  
  patch_ = NULL;
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
__attribute__((always_inline))
#endif
void FMVoice::Render(float* buffer, size_t size) {
  if (!patch_) {
    return;
  }
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
  voice_.RenderSixOp(parameters_, buffer, size);
#else
  voice_.Render(parameters_, buffer, size);
#endif
}

PLAITS_COLD_INIT_ATTR void FMVoice::LoadPatch(const fm::Patch* patch) {
  if (patch == patch_) {
    return;
  }
  patch_ = patch;
  voice_.SetPatch(patch_);
  lfo_.Set(patch_->modulations);
}

const int kNumPatchesPerBank = 32;
const size_t kVoiceBlocks = 3 * 2;  // Three buses, each twice the render size.

PLAITS_COLD_INIT_ATTR void SixOpEngine::Init(BufferAllocator* allocator) {
  patch_index_quantizer_.Init(32, 0.005f, false);
  steady = true;

#if FM1_PLAITS_DIRECT_OUTPUT && UINTPTR_MAX <= UINT32_MAX
  // The routing table is shared by the two FM voices. Keep it in
  // their arena, leaving the header free for a full run of raw frames.
  using Routing = fm::Algorithms<6>;
  static_assert(sizeof(Routing) + (kVoiceBlocks + 1) * kMaxBlockSize * sizeof(float)
      + kNumPatchesPerBank * sizeof(fm::Patch)
#if FM1_SIX_OP_PACK_BANKS
      + alignof(BankCache) - 1 + sizeof(BankCache)
#endif
      <= 8192u, "FM routing and patches must fit the compact arena");
  auto* algorithms = ::new (allocator->Allocate<Routing>()) Routing();
#else
  auto* algorithms = &algorithms_;
#endif
  algorithms->Init();
  for (int i = 0; i < kNumSixOpVoices; ++i) {
    voice_[i].Init(algorithms, kCorrectedSampleRate);
  }
  // Reserve the last block for preserving the tail across size changes.
  temp_buffer_ = allocator->Allocate<float>((kVoiceBlocks + 1) * kMaxBlockSize);
  acc_buffer_ = temp_buffer_ + kVoiceBlocks * kMaxBlockSize;
  // The first half-block has no accumulated tail. The arena may
  // still contain the previous model's scratch samples.
  std::fill(acc_buffer_, acc_buffer_ + kMaxBlockSize, 0.0f);
  patches_ = allocator->Allocate<fm::Patch>(kNumPatchesPerBank);
#if FM1_SIX_OP_PACK_BANKS
  cache_ = allocator->Allocate<BankCache>();
  cache_->bank = NULL;
  cache_->ready = ~0u;
#endif
  
  active_voice_ = kNumSixOpVoices - 1;
  rendered_voice_ = 0;
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::Reset() {
  
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::LoadUserData(const uint8_t* user_data) {
#if FM1_SIX_OP_PACK_BANKS
  // External SysEx may expire immediately after this call. Only keep a
  // pointer for factory banks, which live in flash for the whole session.
  cache_->bank = NULL;
  for (int i = 0; i < 3; ++i) {
    if (user_data == fm_patches_table[i]) cache_->bank = user_data;
  }
  cache_->ready = cache_->bank ? 0u : ~0u;
  if (!cache_->bank)
#endif
  {
    for (int i = 0; i < kNumPatchesPerBank; ++i) {
      patches_[i].Unpack(user_data + i * fm::Patch::SYX_SIZE);
    }
  }
  for (int i = 0; i < kNumSixOpVoices; ++i) {
    voice_[i].UnloadPatch();
  }
}

#if FM1_SIX_OP_PACK_BANKS
// Give each index its original stable address. Both staggered voices can
// still reference different patches, or share one patch and its LFO phase.
__attribute__((noinline)) fm::Patch* SixOpEngine::GetPatch(int index) {
  static_assert(kNumPatchesPerBank == 32, "one readiness bit per patch");
  const uint32_t bit = uint32_t(1) << index;
  fm::Patch* patch = &patches_[index];
  if (!(cache_->ready & bit)) {
    DecodeFactoryPatch(cache_->bank, index, cache_->syx);
    patch->Unpack(cache_->syx);
    cache_->ready |= bit;
  }
  return patch;
}
#endif

static __attribute__((always_inline)) inline void CopyTail(
    float* dest, const float* source) {
#pragma clang loop unroll(full)
  for (size_t i = 0; i < kBlockSize; ++i) dest[i] = source[i];
}

void SixOpEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t total,
    bool* already_enveloped) {
  const bool trigger_unpatched = false;  // Unreachable here; see plaits_config.h.
  int patch_index = patch_index_quantizer_.Process(
      parameters.harmonics * 1.02f);
  
  if (trigger_unpatched) {
    const float t = parameters.morph;
    voice_[0].mutable_lfo()->Scrub(2.0f * kCorrectedSampleRate * t);

    for (int i = 0; i < kNumSixOpVoices; ++i) {
      voice_[i].LoadPatch(GetPatch(patch_index));
      Voice<6>::Parameters* p = voice_[i].mutable_parameters();
      p->sustain = i == 0 ? true : false;
      p->gate = false;
      p->note = parameters.note;
      p->velocity = parameters.accent;
      p->brightness = parameters.timbre;
      p->envelope_control = t;
      voice_[i].set_modulations(voice_[0].lfo());
    }
  } else {
    if (parameters.trigger & TRIGGER_RISING_EDGE) {
      active_voice_ = 1 - active_voice_;
      voice_[active_voice_].LoadPatch(GetPatch(patch_index));
      voice_[active_voice_].mutable_lfo()->Reset();
    }
    static_assert(kNumSixOpVoices == 2, "staggered pair");
    FMVoice& active = voice_[active_voice_];
    FMVoice& other = voice_[1 - active_voice_];
    Voice<6>::Parameters* p = active.mutable_parameters();
    p->note = parameters.note;
    p->velocity = parameters.accent;
    p->envelope_control = parameters.morph;
    p->sustain = false;
    p->gate = parameters.trigger & TRIGGER_HIGH;
    Voice<6>::Parameters* q = other.mutable_parameters();
    q->sustain = false;
    q->gate = false;
  }
  // The control values are stable across a run. Preserve each half
  // block's LFO, modulation and voice order, including the saved tail.
  do {
    const size_t size = parameters.in_blocks && total > kBlockSize
        ? kBlockSize : total;
    FMVoice& active = voice_[active_voice_];
    FMVoice& other = voice_[1 - active_voice_];
    if (!trigger_unpatched) {
      // Both oscillators must advance in order for phase and random state.
      // Evaluate only the modulation source driving this block's voice.
      Lfo* source = active.mutable_lfo();
      source->Advance(float(size));
      if (other.patch() != active.patch()) {
        other.mutable_lfo()->Advance(float(size));
        if (rendered_voice_ == active_voice_) source = other.mutable_lfo();
      }
      FMVoice& playing = voice_[1 - rendered_voice_];
      auto* settings = playing.mutable_parameters();
      settings->brightness = parameters.timbre;
      if (source->modulated()) {
        source->Evaluate();
        playing.set_modulations(*source);
      } else {
        settings->pitch_mod = settings->amp_mod = 0.0f;
      }
    }
    float* temp = temp_buffer_;
    float* const saved = temp + kVoiceBlocks * kMaxBlockSize;
    if (size == kBlockSize) {
      // Start the new mix directly on the previous tail until there is
      // no longer room for all three buses. Then wrap to the start.
      if (acc_buffer_ <= saved - kVoiceBlocks * kBlockSize) {
        temp = acc_buffer_;
      } else {
        CopyTail(temp, acc_buffer_);
      }
      acc_buffer_ = temp + kBlockSize;
#pragma clang loop unroll(full)
      for (size_t i = 0; i < kBlockSize; ++i) temp[kBlockSize + i] = 0.0f;
    } else {
      // Only the first kBlockSize samples moved. A shorter block keeps
      // the rest of the saved tail for a subsequent longer block.
      if (acc_buffer_ != saved) {
        CopyTail(saved, acc_buffer_);
        acc_buffer_ = saved;
      }
      for (size_t i = 0; i < size; ++i) {
        temp[i] = saved[i];
        temp[i + size] = 0.0f;
      }
    }
    rendered_voice_ = 1 - rendered_voice_;
    voice_[rendered_voice_].Render(temp, 2 * size);
    if (size != kBlockSize) {
      for (size_t i = 0; i < size; ++i) saved[i] = temp[size + i];
    }

    const auto output_sample = [&]() {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      // Evaluate SoftLimit(x / scale) on the scaled bus. Multiply numerator
      // and denominator by scale^3, an exact binary exponent shift.
      constexpr float scale = 4.0f * kOperatorScale;
      constexpr float c = 27.0f * scale * scale;
      const float x = *temp++;
      const float xx = x * x;
      *aux++ = *out++ = __builtin_expect(__builtin_fabsf(x) > 3.0f * scale, 0)
          ? (x < 0.0f ? -1.0f : 1.0f)
          : x * (c + xx) / (c * scale + (9.0f * scale) * xx);
#else
      const float x = *temp++ * (0.25f / kOperatorScale);
      *aux++ = *out++ = __builtin_expect(__builtin_fabsf(x) > 3.0f, 0)
          ? (x < 0.0f ? -1.0f : 1.0f) : SoftLimit(x);
#endif
    };
    if (size) {
      size_t groups = (size + 3) / 4;
      if (__builtin_expect((size & 3) != 0, 0)) {
        if ((size & 3) == 1) goto sample_4;
        if (size & 1) goto sample_2;
        goto sample_3;
      }
      do {
        output_sample();
      sample_2:
        output_sample();
      sample_3:
        output_sample();
      sample_4:
        output_sample();
      } while (--groups);
    }
    total -= size;
  } while (total);
}

}  // namespace plaits
