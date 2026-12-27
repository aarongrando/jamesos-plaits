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
void FMVoice::Render(float* buffer, size_t size, BlockCache* cache) {
  if (!patch_) {
    return;
  }
#if FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH && FM1_FM_R3_KERNELS
  voice_.RenderSixOp(parameters_, buffer, size, cache);
#elif FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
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

PLAITS_COLD_INIT_ATTR void FMVoice::SaveState(State* dest) const {
  voice_.SaveState(&dest->voice);
  lfo_.SaveState(&dest->lfo);
}

PLAITS_COLD_INIT_ATTR void FMVoice::RestoreState(const State& src) {
  voice_.RestoreState(src.voice);
  lfo_.RestoreState(src.lfo);
  patch_ = NULL;
}

const int kNumPatchesPerBank = 32;
const size_t kVoiceBlocks = 3 * 2;  // Three buses, each twice the render size.

PLAITS_COLD_INIT_ATTR void SixOpEngine::Init(BufferAllocator* allocator) {
  InitWithPatches(allocator, kNumPatchesPerBank);
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::InitForVoice(BufferAllocator* allocator) {
  // Voice keeps the engine in its arena as well, beside a long run's buffers.
  static_assert(sizeof(SixOpEngine)
#if FM1_PLAITS_DIRECT_OUTPUT && UINTPTR_MAX <= UINT32_MAX
      + sizeof(fm::Algorithms<6>)
#endif
      + (kVoiceBlocks + 1) * kMaxBlockSize * sizeof(float)
      + kNumSixOpVoices * sizeof(fm::Patch)
      + alignof(BankCache) - 1 + sizeof(BankCache)
      <= 6080u, "FM engine must leave room for a long run");
  InitWithPatches(allocator, kNumSixOpVoices);
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::InitWithPatches(
    BufferAllocator* allocator, int num_patches) {
  patch_index_quantizer_.Init(32, 0.005f, false);
  steady = true;

#if FM1_PLAITS_DIRECT_OUTPUT && UINTPTR_MAX <= UINT32_MAX
  // The routing table is shared by the two FM voices. Keep it in
  // their arena, leaving the header free for a full run of raw frames.
  using Routing = fm::Algorithms<6>;
  static_assert(sizeof(Routing) + (kVoiceBlocks + 1) * kMaxBlockSize * sizeof(float)
      + kNumPatchesPerBank * sizeof(fm::Patch)
      + alignof(BankCache) - 1 + sizeof(BankCache)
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
  patches_ = allocator->Allocate<fm::Patch>(num_patches);
  cache_ = allocator->Allocate<BankCache>();
  cache_->bank = NULL;
  cache_->per_voice = num_patches == kNumSixOpVoices;
  std::fill(cache_->slot_index, cache_->slot_index + kNumSixOpVoices, -1);
#if FM1_SIX_OP_PACK_BANKS
  cache_->ready = ~0u;
#endif
  
  active_voice_ = kNumSixOpVoices - 1;
  rendered_voice_ = 0;
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::Reset() {
  
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::SaveState(SavedState* dest) const {
  static_assert(sizeof(SavedState) <= 500u, "Voice keeps this for every model");
  for (int i = 0; i < kNumSixOpVoices; ++i) {
    voice_[i].SaveState(&dest->voice[i]);
  }
  // As in Render, only the first kBlockSize samples ever move.
  const float* const saved = temp_buffer_ + kVoiceBlocks * kMaxBlockSize;
  std::copy(acc_buffer_, acc_buffer_ + kBlockSize, dest->tail);
  std::copy(saved + kBlockSize, saved + kMaxBlockSize, dest->tail + kBlockSize);
  dest->patch_index = patch_index_quantizer_.quantized_value();
  dest->active_voice = active_voice_;
  dest->rendered_voice = rendered_voice_;
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::RestoreState(const SavedState& src) {
  for (int i = 0; i < kNumSixOpVoices; ++i) {
    voice_[i].RestoreState(src.voice[i]);
  }
  acc_buffer_ = temp_buffer_ + kVoiceBlocks * kMaxBlockSize;
  std::copy(src.tail, src.tail + kMaxBlockSize, acc_buffer_);
  patch_index_quantizer_.set_quantized_value(src.patch_index);
  active_voice_ = src.active_voice;
  rendered_voice_ = src.rendered_voice;
}

PLAITS_COLD_INIT_ATTR void SixOpEngine::LoadUserData(const uint8_t* user_data) {
  for (int i = 0; i < kNumSixOpVoices; ++i) {
    voice_[i].UnloadPatch();
    cache_->slot_index[i] = -1;
  }
  if (cache_->per_voice) {
    cache_->bank = user_data;
    return;
  }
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
}

inline void SixOpEngine::UnpackPatch(int index, fm::Patch* patch) {
#if FM1_SIX_OP_PACK_BANKS
  DecodeFactoryPatch(cache_->bank, index, cache_->syx);
  patch->Unpack(cache_->syx);
#else
  patch->Unpack(cache_->bank + index * fm::Patch::SYX_SIZE);
#endif
}

// Two voices on the same patch must get the same address: they then share one
// LFO. A patch must also stay in place for as long as a voice plays it.
__attribute__((noinline)) fm::Patch* SixOpEngine::GetPatch(int index) {
  if (cache_->per_voice) {
    for (int i = 0; i < kNumSixOpVoices; ++i) {
      if (cache_->slot_index[i] == index) return &patches_[i];
    }
    static_assert(kNumSixOpVoices == 2, "one slot is always free");
    const int slot = voice_[1 - active_voice_].patch() == &patches_[0] ? 1 : 0;
    // The active voice may be leaving this very slot. Its address no longer
    // stands for the patch it had.
    voice_[active_voice_].UnloadPatch();
    UnpackPatch(index, &patches_[slot]);
    cache_->slot_index[slot] = index;
    return &patches_[slot];
  }
#if FM1_SIX_OP_PACK_BANKS
  static_assert(kNumPatchesPerBank == 32, "one readiness bit per patch");
  const uint32_t bit = uint32_t(1) << index;
  if (!(cache_->ready & bit)) {
    UnpackPatch(index, &patches_[index]);
    cache_->ready |= bit;
  }
#endif
  return &patches_[index];
}

static __attribute__((always_inline)) inline void CopyTail(
    float* dest, const float* source) {
#pragma clang loop unroll(full)
  for (size_t i = 0; i < kBlockSize; ++i) dest[i] = source[i];
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM

// Clip and scale the mix to both outputs.
//
// Evaluate SoftLimit(x / scale) on the scaled bus. Multiply numerator
// and denominator by scale^3, an exact binary exponent shift. The curve is
// exactly 1 at x = 3 * scale, so clamping its input clips the output.
// In the denominator, round 9*x before multiplying by x again, as in
// stmlib::SoftLimit. Squaring x first loses the reference's last bit.
//
// For a finite float, signed minimum with the positive limit clamps
// only positive values. Unsigned minimum with the negative limit then
// clamps negative values by magnitude. Both preserve either sign of zero.
//
// Load the first sample of each group in C++. For the rest, pair the next
// load and the two previous stores with arithmetic. The final step omits
// the load, so even an exact-size input is safe.
//
// A full block also clears the samples two blocks ahead: the mix of the next
// block there starts from silence. The input pointer is 16 samples ahead of
// a group, to reach both ends with short offsets.
#define FM1_R3_LIMIT_NEXT(n) "  #\n\t%[x] = [%[in]+-" #n "]"
#define FM1_R3_LIMIT_CLEAR(n) "  #\n\t[%[in]+" #n "] = %[zero]"
#define FM1_R3_LIMIT(clear, next) \
    "%[x] = smin(%[x], %[high])\n\t" \
    "%[x] = umin(%[x], %[low])\n\t" \
    "%[q] = %[x] * %[x] (f)\n\t" \
    "%[d] = %[x] * %[c2] (f)" clear "\n\t" \
    "%[d] = %[d] * %[x] (f)\n\t" \
    "%[q] = %[q] + %[c0] (f)\n\t" \
    "%[d] = %[d] + %[c1] (f)\n\t" \
    "%[q] = %[x] * %[q] (f)" next "\n\t" \
    "%[q] = %[q] / %[d] (f)\n\t"
#define FM1_R3_LIMIT_STORE(clear, next) \
    "%[x] = smin(%[x], %[high])\n\t" \
    "%[x] = umin(%[x], %[low])  #\n\t" \
    "[%[out]++=4] = %[q]\n\t" \
    "%[q] = %[x] * %[x] (f)  #\n\t" \
    "[%[aux]++=4] = %[q]\n\t" \
    "%[d] = %[x] * %[c2] (f)" clear "\n\t" \
    "%[d] = %[d] * %[x] (f)\n\t" \
    "%[q] = %[q] + %[c0] (f)\n\t" \
    "%[d] = %[d] + %[c1] (f)\n\t" \
    "%[q] = %[x] * %[q] (f)" next "\n\t" \
    "%[q] = %[q] / %[d] (f)\n\t"

static __attribute__((always_inline)) inline void Limit(
    const float* in, float*& out, float*& aux, size_t size) {
  if (__builtin_expect(!size, 0)) return;
  constexpr float scale = 4.0f * kOperatorScale;
  constexpr float c = 27.0f * scale * scale;
  const float* end = in + size;
  // Produce these here. The compiler would keep them in registers across
  // the operators, or put them back there after each call.
  float high, low;
  __asm__("%0 = %1" : "=r"(high) : "i"(0x4e400000));  // 3 * scale
  __asm__("%0 = %1" : "=r"(low) : "i"(0xce400000));
  static_assert(3.0f * scale == 805306368.0f, "limits of the clamp");
  float x, q, d;
#define FM1_R3_LIMIT_OUTPUTS \
    [x] "+&w"(x), [q] "=&w"(q), [d] "=&w"(d), [in] "+&w"(in), \
    [out] "+&w"(out), [aux] "+&w"(aux)
#define FM1_R3_LIMIT_INPUTS \
    [high] "r"(high), [low] "r"(low), [c0] "r"(c), \
    [c1] "r"(c * scale), [c2] "r"(9.0f * scale)
  if (__builtin_expect(size == kBlockSize, 1)) {
    static_assert(kBlockSize == 12, "two groups of six samples");
    in += 16;
    end += 16;
    do {
      x = in[-16];
      __asm__(FM1_R3_LIMIT(FM1_R3_LIMIT_CLEAR(32), FM1_R3_LIMIT_NEXT(60))
              FM1_R3_LIMIT_STORE(FM1_R3_LIMIT_CLEAR(36), FM1_R3_LIMIT_NEXT(56))
              FM1_R3_LIMIT_STORE(FM1_R3_LIMIT_CLEAR(40), FM1_R3_LIMIT_NEXT(52))
              FM1_R3_LIMIT_STORE(FM1_R3_LIMIT_CLEAR(44), FM1_R3_LIMIT_NEXT(48))
              FM1_R3_LIMIT_STORE(FM1_R3_LIMIT_CLEAR(48), FM1_R3_LIMIT_NEXT(44))
              FM1_R3_LIMIT_STORE(FM1_R3_LIMIT_CLEAR(52), "")
              "%[in] = %[in] + 24  #\n\t"
              "[%[out]++=4] = %[q]\n\t"
              "[%[aux]++=4] = %[q]"
              : FM1_R3_LIMIT_OUTPUTS
              : FM1_R3_LIMIT_INPUTS, [zero] "w"(0.0f)
              : "memory", "cc");
    } while (in != end);
  } else {
    do {
      x = *in++;
      __asm__(FM1_R3_LIMIT("", "")
              "[%[out]++=4] = %[q]\n\t"
              "[%[aux]++=4] = %[q]"
              : FM1_R3_LIMIT_OUTPUTS : FM1_R3_LIMIT_INPUTS : "memory", "cc");
    } while (in != end);
  }
}

#undef FM1_R3_LIMIT_NEXT
#undef FM1_R3_LIMIT
#undef FM1_R3_LIMIT_STORE
#undef FM1_R3_LIMIT_CLEAR
#undef FM1_R3_LIMIT_OUTPUTS
#undef FM1_R3_LIMIT_INPUTS

#else

static inline void Limit(
    float* in, float*& out, float*& aux, size_t size) {
  // As on R3, a full block clears the samples two blocks ahead.
  if (size == kBlockSize) std::fill(in + 24, in + 36, 0.0f);
  while (size--) {
    const float x = *in++ * (0.25f / kOperatorScale);
    *aux++ = *out++ = __builtin_expect(__builtin_fabsf(x) > 3.0f, 0)
        ? (x < 0.0f ? -1.0f : 1.0f) : SoftLimit(x);
  }
}

#endif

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
  }

  static_assert(kNumSixOpVoices == 2, "staggered pair");
  FMVoice& active = voice_[active_voice_];
  FMVoice& other = voice_[1 - active_voice_];
  // Two voices on one patch share the LFO of the active one.
  const bool shared = other.patch() == active.patch();
  if (!trigger_unpatched) {
    Voice<6>::Parameters* p = active.mutable_parameters();
    p->note = parameters.note;
    p->velocity = parameters.accent;
    p->envelope_control = parameters.morph;
    p->brightness = parameters.timbre;
    p->pitch_mod = p->amp_mod = 0.0f;
    p->sustain = false;
    p->gate = parameters.trigger & TRIGGER_HIGH;
    Voice<6>::Parameters* q = other.mutable_parameters();
    q->brightness = parameters.timbre;
    q->pitch_mod = q->amp_mod = 0.0f;
    q->sustain = false;
    q->gate = false;
  }
  // The control values are stable across a run. Preserve each half
  // block's LFO, modulation and voice order, including the saved tail.
  const size_t longest = parameters.in_blocks ? kBlockSize : total;
  FMVoice* playing = &voice_[1 - rendered_voice_];
  FMVoice* waiting = &voice_[rendered_voice_];
  FMVoice::BlockCache caches[kNumSixOpVoices];
  FMVoice::BlockCache* cache = &caches[0];
  FMVoice::BlockCache* next_cache = &caches[1];
  cache->ready = next_cache->ready = false;
  do {
    const size_t size = min(total, longest);
    if (!trigger_unpatched) {
      // Both oscillators must advance in order for phase and random state.
      // Evaluate only the modulation source driving this block's voice.
      active.mutable_lfo()->Advance(float(size));
      if (!shared) other.mutable_lfo()->Advance(float(size));
      Lfo* source = shared ? active.mutable_lfo() : playing->mutable_lfo();
      // Once an LFO modulates its voice, it does so until the next note.
      if (__builtin_expect(source->modulated(), 0)) {
        source->Evaluate();
        playing->set_modulations(*source);
      }
    }
    float* temp = temp_buffer_;
    float* const saved = temp + kVoiceBlocks * kMaxBlockSize;
    if (__builtin_expect(size == kBlockSize, 1)) {
      // Start the new mix directly on the previous tail until there is
      // no longer room for all three buses. Then wrap to the start.
      // Limit has cleared the block after a tail which did not wrap.
      if (__builtin_expect(
              acc_buffer_ <= saved - kVoiceBlocks * kBlockSize, 1)) {
        temp = acc_buffer_;
      } else {
        CopyTail(temp, acc_buffer_);
        std::fill(temp + kBlockSize, temp + 2 * kBlockSize, 0.0f);
      }
      acc_buffer_ = temp + kBlockSize;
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
      cache->ready = false;
    }
    playing->Render(temp, 2 * size, cache);
    if (__builtin_expect(size != kBlockSize, 0)) {
      for (size_t i = 0; i < size; ++i) saved[i] = temp[size + i];
    }

    Limit(temp, out, aux, size);
    FMVoice* const played = playing;
    playing = waiting;
    waiting = played;
    FMVoice::BlockCache* const used = cache;
    cache = next_cache;
    next_cache = used;
    total -= size;
  } while (total);
  rendered_voice_ = waiting == &voice_[1];
}

}  // namespace plaits
