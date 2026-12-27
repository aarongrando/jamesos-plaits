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
// 8x8x3 wave terrain.

#include "plaits/dsp/engine/wavetable_engine.h"

#include <algorithm>

#include "plaits/resources.h"

namespace plaits {

using namespace std;
using namespace stmlib;

const int kNumBanks = 4;
const int kNumWavesPerBank = 64;
const int kNumWaves = 192;
const int kNumCustomWaves = 15;

// Every Z plane carries its own nine neighbors for X/Y at the upper
// endpoint. Z visits the banks up and then down again, and ends at a
// second copy of the first bank, which is stored in front of the four.
const int kMapTail = 9;
const int kMapStride = kNumWavesPerBank + kMapTail;
const int kMapPlanes = kNumBanks + 1;

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// While the position rests, a note reads the same table steps in every
// cycle. Keep the cubics of the first ones in the rest of the 8 KiB arena
// of a chord voice, behind the map and the position they belong to.
const int kCacheWords = 72 * 16;
// No cubic starts with this value: it is not a whole number.
const uint32_t kNoCubic = 1;
const uint32_t kExternalWaves = 0xffffffffu;
#endif

struct WavetableEngine::WaveData {
  // The R3 loop takes the map address directly from the engine.
  const int16_t* map[kMapPlanes * kMapStride];
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  uint32_t cubics[1 + kCacheWords];
  float note;
  float frequency;
#endif
};

const size_t kTableSize = 128;
const float kTableSizeF = float(kTableSize);

PLAITS_COLD_INIT_ATTR void WavetableEngine::Init(BufferAllocator* allocator) {
  phase_ = 0.0f;

  x_lp_ = 0.0f;
  y_lp_ = 0.0f;
  z_lp_ = 0.0f;
  
  x_pre_lp_ = 0.0f;
  y_pre_lp_ = 0.0f;
  z_pre_lp_ = 0.0f;

  previous_x_ = 0.0f;
  previous_y_ = 0.0f;
  previous_z_ = 0.0f;
  previous_f0_ = a0 * kTableSizeF;

  diff_out_.Init();
  
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  static_assert(__builtin_offsetof(WaveData, map) == 0 &&
                    2 * kMaxRunSize * sizeof(float) + sizeof(WaveData) <= 8192,
                "the wave map and its caches must fit a compact arena");
#endif
  data_ = allocator->Allocate<WaveData>(1);
}

PLAITS_COLD_INIT_ATTR void WavetableEngine::Reset() {
  
}

PLAITS_COLD_INIT_ATTR void WavetableEngine::LoadUserData(const uint8_t* user_data) {
  const int16_t** const map = data_->map + kMapStride;
  for (int bank = 0; bank < kNumBanks; ++bank) {
    for (int wave = 0; wave < kNumWavesPerBank; ++wave) {
      int i = bank * kNumWavesPerBank + wave;

      int w = i;
      if (bank == kNumBanks - 1) {
        w = user_data ? user_data[wave] : (w * 101 % kNumWaves);
      }

      const int16_t* base = wav_integrated_waves;
      if (w >= kNumWaves) {
        base = (const int16_t*)(user_data + 64);
        w = min(w - kNumWaves, kNumCustomWaves);
      }
      map[bank * kMapStride + wave] =
          base + size_t(w) * (kTableSize + 4);
    }
  }
  // X/Y at the far edge reads into the next bank. The last bank
  // repeats its last row and final sample.
  for (int bank = 0; bank < kNumBanks - 1; ++bank) {
    auto next = map + (bank + 1) * kMapStride;
    std::copy(next, next + kMapTail, next - kMapTail);
  }
  auto end = map + kNumBanks * kMapStride - kMapTail;
  std::copy(end - 8, end, end);
  end[8] = end[-1];

  // The upper Z endpoint mirrors bank zero and wraps back to the
  // beginning of bank zero for its nine neighbors.
  std::copy(map, map + kNumWavesPerBank, data_->map);
  std::copy(map, map + kMapTail, data_->map + kNumWavesPerBank);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Custom samples can change in place between calls. Only retain
  // coefficients across calls for the built-in, immutable wave bank.
  data_->cubics[0] = user_data ? kExternalWaves : 0;
  // Another model may have used the arena since the last visit.
  data_->note = __builtin_nanf("");
#endif
}

inline float Clamp(float x, float amount) {
  x = x - 0.5f;
  x *= amount;
  x = FiniteClamp(x, -0.5f, 0.5f);
  x += 0.5f;
  return x;
}

static inline float Quantize(float x, float amount) {
  MAKE_INTEGRAL_FRACTIONAL(x);
  x_fractional += amount * (Clamp(x_fractional, 16.0f) - x_fractional);
  return static_cast<float>(x_integral) + x_fractional;
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// The R3 build allows reassociation. Keep every rounding of the original.
#define WAVETABLE_EXACT_FP \
  _Pragma("clang fp reassociate(off) contract(off)")
#else
#define WAVETABLE_EXACT_FP
#endif

static inline float Mac(float x, float y, float z, float bias = 0.0f) {
  WAVETABLE_EXACT_FP
  return (x + y * z) - bias;
}

// Keep the rounded update visible under relaxed FP. A small nonzero step
// can round back to the previous value on every sample of this block.
static inline bool Stationary(float previous, float next) {
#if defined(__clang__)
  __asm__("" : "+r"(next));
#endif
  return previous == next;
}

// The table is an integral. Its output level falls with the pitch, in table
// samples per frame, and the last factor fades the highest notes.
static inline float DifferenceGain(float f0) {
  float scale = 131072.0f;
  float edge = 0.95f * kTableSizeF;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Keep these constants out of the frames that hold their pitch.
  __asm__ volatile("" : "+r"(scale), "+r"(edge));
#endif
  return (1.0f / (f0 * scale)) * (edge - f0);
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM

namespace {

// The state of a run, addressed from the center by short loads.
struct Run {
  float x, y, z;
  float x_target, y_target, z_target;
  float x_step, y_step, z_step;
  float x_lp, y_lp, z_lp;
  float lp_coefficient;
  float x_integral, y_integral, z_integral;
  float f0;
  float p_integral;
  float gain;
  float cutoff;
  Differentiator difference;
  float* out;
  float* aux;
  float half;
  float aux_step;
  float one;
  const int16_t* const* next_waves;
  const int16_t* const* waves;
  int planes;
  int limit;
  float f0_step;
  const int16_t* const* map;
  int moving;
};
static_assert(sizeof(Run) == 136 && __builtin_offsetof(Run, f0) == 64,
              "The R3 loops use fixed byte offsets");

// A resting run has no use for the steps. y_step has log2 of the size of a
// kept step, z_step the center of the first one and x_step that of the
// planes for the steps above the limit.
__attribute__((noinline, minsize)) void KeepCubics(
    void* cache, float* center, Run* run) {
  uint32_t* const words = static_cast<uint32_t*>(cache);
  const int zi = static_cast<int>(run->z_lp);
  const int x = static_cast<int>(run->x_lp);
  const uint32_t key =
      1 + x + 8 * (static_cast<int>(run->y_lp) + 8 * zi);
  __builtin_memcpy(&run->x_step, &center, 4);
  if (words[0] == kExternalWaves) return;
  if (words[0] != key) {
    words[0] = key;
#pragma clang loop unroll(disable)
    for (int i = 1; i <= kCacheWords; i += 16) words[i] = kNoCubic;
  }
  int shift = 7;
  if (zi == kNumBanks - 1) shift = 6;
  run->limit = (kCacheWords * 4) >> shift;
  const uint32_t* const first = words + 1 + 16;
  __builtin_memcpy(&run->y_step, &shift, 4);
  __builtin_memcpy(&run->z_step, &first, 4);
}

}  // namespace

// The loops of RenderRun and Plane, with every operation in the same order,
// scheduled for R3. The state and the coefficients load beside arithmetic.
// Four copies of the inner loop serve held and moving positions in one or two
// planes. They share the code that enters a cell and loads its cubics.
//
// r15 holds the phase, r14 the output end and r13 the fraction. r7
// points to the center of Run. r6 selects the planes or a cached cubic.
// AUX is always written: its buffer exists, and skipping it saves nothing.
void WavetableEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  WAVETABLE_EXACT_FP
  if (!size) return;
  if (__builtin_expect(data_->note != parameters.note, 0)) {
    data_->note = parameters.note;
    data_->frequency = NoteToFrequency(data_->note);
  }
  // The portable Render below in two parts. Loads and stores share packets
  // with the arithmetic of other steps.
  static_assert(__builtin_offsetof(EngineParameters, morph) ==
                    __builtin_offsetof(EngineParameters, timbre) + 4 &&
                __builtin_offsetof(EngineParameters, harmonics) ==
                    __builtin_offsetof(EngineParameters, timbre) + 8,
                "R3 controls");
  register float x __asm__("r3");
  register float y __asm__("r6");
  register float z __asm__("r7");
  register float lp_coefficient __asm__("r11");
  register float quantization __asm__("r12") = 0.05f;
  register uint32_t changed __asm__("r0");
  register float* const state __asm__("r4") = &phase_;
  register float f0 __asm__("r13") = data_->frequency;
  {
    register const float* controls __asm__("r5") = &parameters.timbre;
    register float range __asm__("r14") = 6.9999f;
    register float fast __asm__("r15") = 0.2f;
    __asm__ volatile(
      "r0 = [r5+0]\n"
      "r1 = [r5+4]\n"
      "r8 = r0 * r14 (f) #\nr2 = [r5+8]\n"
      "r9 = r1 * r14 (f) #\nr0 = [r4+4]\n"
      "r10 = r2 * r14 (f) #\nr1 = [r4+8]\n"
      "r8 = r8 - r0 (f) #\nr2 = [r4+12]\n"
      "r9 = r9 - r1 (f)\n"
      "r10 = r10 - r2 (f)\n"
      "r8 = r8 * r15 (f)\n"
      "r9 = r9 * r15 (f)\n"
      "r10 = r10 * r12 (f)\n"
      "r3 = r0 + r8 (f)\n"
      "r6 = r1 + r9 (f) #\n[r4+4] = r3\n"
      "r0 = r0 ^ r3 #\n[r4+8] = r6\n"
      "r7 = r2 + r10 (f)\n"
      "r1 = r1 ^ r6 #\n[r4+12] = r7\n"
      "r8 = 0x40400000\n"
      "r2 = r2 ^ r7\n"
      "r12 = r7 - r8 (f)\n"
      "r9 = 0\n"
      "r0 = r0 | r1\n"
      "r12 = fmax(r12, r9)\n"
      "r10 = 0x3f800000\n"
      "r12 = fmin(r12, r10)\n"
      "r9 = r12 * r8 (f)\n"
      "r8 = 0x40800000\n"
      "r9 = r8 - r9 (f)\n"
      "r11 = r13 + r13 (f)\n"
      "r11 = r11 * r9 (f)\n"
      "r8 = 0x3c23d70a\n"
      "r11 = fmax(r11, r8)\n"
      "r8 = 0x3dcccccd\n"
      "r11 = fmin(r11, r8)\n"
      "r0 = r0 | r2\n"
        : "=r"(x), "=r"(y), "=r"(z), "=r"(lp_coefficient),
          "+r"(quantization), "=r"(changed)
        : "r"(state), "r"(controls), "r"(range), "r"(fast), "r"(f0)
        : "r1", "r2", "r8", "r9", "r10", "cc", "memory");
  }
  const bool still = changed == 0;
  if (quantization > 0.0f) {
    const float amount = quantization;
    const float c = lp_coefficient;
    const float f = f0;
    const float qx = Quantize(x, amount);
    const float qy = y, qz = z;
    const float ry = Quantize(qy, amount);
    const float rz = Quantize(qz, amount);
    x = qx;
    y = ry;
    z = rz;
    lp_coefficient = c;
    f0 = f;
  }

  Run run;
  float planes[32];
  register float phase __asm__("r15");
  bool moving;
  {
    register float* center __asm__("r5") = &run.f0;
    register float* l __asm__("r8") = out;
    register float* r __asm__("r9") = aux;
    register uint32_t n __asm__("r12") = size;
    register float length __asm__("r14") = kTableSizeF;
    // A step that rounds back to its input repeats for the whole run.
    // Without any change the first frame leaves the state as it was.
    __asm__ volatile(
      "r12 = itof(r12) #\nr0 = [r4+28]\n"
      "r13 = r13 * r14 (f) #\nr1 = [r4+32]\n"
      "r15 = r3 - r0 (f) #\nr2 = [r4+36]\n"
      "r3 = r8\n"
      "r8 = r15 / r12 (f) #\n[r5+24] = r3\n"
      "r3 = r9\n"
      "r9 = r6 - r1 (f) #\n[r5+28] = r3\n"
      "r9 = r9 / r12 (f) #\nr3 = [r4+40]\n"
      "r10 = r7 - r2 (f)\n"
      "r10 = r10 / r12 (f) #\nr6 = [r4+16]\n"
      "r14 = r13 - r3 (f)\n"
      "r14 = r14 / r12 (f)\n"
      "r7 = r0 + r8 (f)\n"
      "r0 = r0 ^ r7 #\n[r5+-52] = r7\n"
      "r15 = r7 - r6 (f)\n"
      "r15 = r15 * r11 (f)\n"
      "r12 = r6 + r15 (f)\n"
      "r7 = r12\n"
      "r6 = r6 ^ r12 #\n[r5+-28] = r7\n"
      "r13 = r0 | r6\n"
      "r0 = r8 #\nr6 = [r4+20]\n"
      "r7 = r1 + r9 (f) #\n[r5+-40] = r0\n"
      "r1 = r1 ^ r7 #\n[r5+-48] = r7\n"
      "r15 = r7 - r6 (f)\n"
      "r15 = r15 * r11 (f)\n"
      "r12 = r6 + r15 (f)\n"
      "r13 = r13 | r1\n"
      "r7 = r12\n"
      "r6 = r6 ^ r12 #\n[r5+-24] = r7\n"
      "r13 = r13 | r6\n"
      "r0 = r9 #\nr6 = [r4+24]\n"
      "r7 = r2 + r10 (f) #\n[r5+-36] = r0\n"
      "r2 = r2 ^ r7 #\n[r5+-44] = r7\n"
      "r15 = r7 - r6 (f)\n"
      "r15 = r15 * r11 (f)\n"
      "r12 = r6 + r15 (f)\n"
      "r13 = r13 | r2\n"
      "r7 = r12\n"
      "r6 = r6 ^ r12 #\n[r5+-20] = r7\n"
      "r13 = r13 | r6\n"
      "r0 = r10\n"
      "r7 = r3 + r14 (f) #\n[r5+-32] = r0\n"
      "r3 = r3 ^ r7 #\n[r5+0] = r7\n"
      "if (r3 == 0) %{\nr14 = 0\n%}\n"
      "r13 = r13 | r3 #\nr6 = [r4+0]\n"
      "r0 = r14 #\nr1 = [r4+48]\n"
      "r12 = 0x48000000\n"
      "r15 = r7 * r12 (f) #\n[r5+60] = r0\n"
      "r2 = 0x3f800000\n"
      "r15 = r2 / r15 (f) #\n[r5+16] = r1\n"
      "r12 = 0x42f33333\n"
      "r12 = r12 - r7 (f) #\n[r5+40] = r2\n"
      "r3 = r15 * r12 (f) #\nr1 = [r4+52]\n"
      "r0 = fmin(r7, r2) #\n[r5+8] = r3\n"
      "r15 = r6 + r7 (f) #\n[r5+20] = r1\n"
      "r1 = r11 #\n[r5+12] = r0\n"
      "r0 = 0 #\n[r5+-16] = r1\n"
      "r1 = 0x3f000000 #\n[r5+56] = r0\n"
      "r2 = [r4+44]\n"
      "r0 = 0x3d000000 #\n[r5+32] = r1\n"
      "r2 = r2 + 292 #\n[r5+36] = r0\n"
      "r0 = 8\n"
      "[r5+64] = r2\n"
      "[r5+68] = r0\n"
        : "+r"(x), "+r"(y), "+r"(z), "+r"(f0), "+r"(n), "+r"(l), "+r"(r),
          "+r"(length), "=r"(phase)
        : "r"(state), "r"(center), "r"(lp_coefficient)
        : "r0", "r1", "r2", "r10", "cc", "memory");
    uint32_t change;
    __builtin_memcpy(&change, &f0, sizeof(change));
    moving = change != 0;
  }
  steady = false;
  if (__builtin_expect(!moving, 0)) {
    steady = still;
    run.moving = 0;
    const float start = phase;
    KeepCubics(data_->cubics, planes + 16, &run);
    phase = start;
  }

  register float* cells __asm__("r6") = planes + 16;
  register float* center __asm__("r7") = &run.f0;
  register float* const end __asm__("r14") = out + size;
  __asm__ volatile(
      ".Llocate%=:\n"
      "r8 = 7 #\n"
      "r0 = [r7+-20]\n"
      "r9 = 0\n"
      "r1 = ftof(r0) (trunc)\n"
      "r10 = ftoi(r0) (trunc) #\n"
      "r2 = [r7+-24]\n"
      "r0 = r0 - r1 (f) #\n"
      "[r7+-4] = r1\n"
      "r1 = smax(r10, r9)\n"
      "r0 = ftof(r2) (trunc) #\n"
      "[r7+-56] = r0\n"
      "r1 = smin(r1, r8)\n"
      "r0 = r2 - r0 (f) #\n"
      "[r7+-8] = r0\n"
      "r8 = ftoi(r2) (trunc)\n"
      "r3 = 292 #\n"
      "[r7+-60] = r0\n"
      "r0 = r1 - 3\n"
      "ifs (r1 > 3) {\n"
      "r3 = -292\n"
      "r1 = 7 - r1\n"
      "}\n"
      "r10 = r1 * 0x124\n"
      "r2 = [r7+68]\n"
      "r8 = r8 << 5 #\n"
      "r1 = [r7+-28]\n"
      "r0 = r0 + r2\n"
      "r2 = ftof(r1) (trunc)\n"
      "r4 = [r7+64]\n"
      "r8 = r8 + r10 #\n"
      "[r7+52] = r0\n"
      "r10 = ftoi(r1) (trunc)\n"
      "r0 = r1 - r2 (f) #\n"
      "[r7+-12] = r2\n"
      "r8 = r4 + r8\n"
      "r9 = r10 << 2 #\n"
      "[r7+-64] = r0\n"
      "r0 = r8 + r9\n"
      "r3 = r0 + r3 #\n"
      "[r7+48] = r0\n"
      "[r7+44] = r3\n"
      "r0 = 0x43000000\n"
      "goto .Lstep%=\n"
      ".Lcached%=:\n"
      "r1 = [r7+-36]\n"
      "r0 = [r7+-32]\n"
      "r10 = r8 << r1 #\n"
      "r1 = [r7+52]\n"
      "r6 = r10 + r0 #\n"
      "[r7+4] = r3\n"
      "r0 = [r6+-64]\n"
      "if (r0 == 1) goto .Lbuild%=\n"
      "if (r1 != 0) goto .Lheld%=\n"
      ".Lhold%=:\n"
      "r12 = [r6+-48]\n"
      "r11 = [r7+0]\n"
      "r10 = [r6+-16]\n"
      ".Lhold_frame%=:\n"
      "r8 = r10 * r13 (f) #\n"
      "r0 = [r6+-12]\n"
      "r1 = r12 * r13 (f) #\n"
      "r2 = [r6+-44]\n"
      "r0 = r8 - r0 (f) #\n"
      "r3 = [r6+-60]\n"
      "r1 = r1 - r2 (f) #\n"
      "r2 = [r6+-8]\n"
      "r8 = r0 * r13 (f) #\n"
      "r0 = [r7+32]\n"
      "r9 = r1 * r13 (f) #\n"
      "r1 = [r6+-40]\n"
      "r2 = r8 + r2 (f) #\n"
      "r4 = [r6+-64]\n"
      "r8 = r13 * r0 (f) #\n"
      "r0 = [r6+-28]\n"
      "r9 = r9 + r1 (f) #\n"
      "r1 = [r6+-4]\n"
      "r2 = r2 * r8 (f) #\n"
      "r5 = [r6+-36]\n"
      "r9 = r9 * r8 (f) #\n"
      "r0 = [r6+-32]\n"
      "r1 = r2 + r1 (f)\n"
      "r2 = r9 + r5 (f)\n"
      "r9 = r4 * r13 (f)\n"
      "r0 = r0 * r13 (f) #\n"
      "r4 = [r6+-28]\n"
      "r9 = r9 - r3 (f)\n"
      "r0 = r0 - r4 (f)\n"
      "r9 = r9 * r13 (f) #\n"
      "r3 = [r6+-56]\n"
      "r0 = r0 * r13 (f) #\n"
      "r4 = [r6+-24]\n"
      "r3 = r9 + r3 (f)\n"
      "r0 = r0 + r4 (f) #\n"
      "r4 = [r6+-52]\n"
      "r3 = r3 * r8 (f) #\n"
      "r5 = [r6+-20]\n"
      "r0 = r0 * r8 (f)\n"
      "r8 = r3 + r4 (f)\n"
      "r0 = r0 + r5 (f) #\n"
      "r3 = [r7+-64]\n"
      "r2 = r2 - r8 (f)\n"
      "r1 = r1 - r0 (f)\n"
      "r9 = r2 * r3 (f)\n"
      "r1 = r1 * r3 (f)\n"
      "r2 = r8 + r9 (f) #\n"
      "r3 = [r7+24]\n"
      "r0 = r0 + r1 (f)\n"
      "r1 = r3 + 4 #\n"
      "r4 = [r7+-60]\n"
      "r0 = r0 - r2 (f) #\n"
      "r5 = [r7+20]\n"
      "r0 = r0 * r4 (f) #\n"
      "r4 = [r7+16]\n"
      "r0 = r2 + r0 (f) #\n"
      "[r7+24] = r1\n"
      "r8 = r0 - r5 (f) #\n"
      "[r7+20] = r0\n"
      "r8 = r8 - r4 (f) #\n"
      "r0 = [r7+12]\n"
      "r0 = r8 * r0 (f) #\n"
      "r2 = [r7+28]\n"
      "r0 = r4 + r0 (f) #\n"
      "r4 = [r7+8]\n"
      "r5 = r2 + 4\n"
      "r0 = r0 * r4 (f) #\n"
      "[r7+16] = r0\n"
      "r0 = r0 + 0x2800000 #\n"
      "[r3+0] = r0\n"
      "r0 = ftoi(r0) (trunc) #\n"
      "[r7+28] = r5\n"
      "r0 = itof(r0) #\n"
      "r3 = [r7+36]\n"
      "r8 = r0 * r3 (f)\n"
      "[r2+0] = r8\n"
      "if (r1 == r14) goto .Ldone%=\n"
      "r15 = r15 + r11 (f) #\n"
      "r0 = [r7+4]\n"
      "r13 = r15 - r0 (f) #\n"
      "r0 = [r7+40]\n"
      "if (r13 < r0) goto .Lhold_frame%=\n"
      "r0 = 0x43000000 #\n"
      "r6 = [r7+-40]\n"
      ".Lstep%=:\n"
      "iff (r15 >= r0) goto .Lwrap%=\n"
      ".Lwrapped%=:\n"
      "r8 = ftoi(r15) (trunc) #\n"
      "r2 = [r7+48]\n"
      "r3 = ftof(r15) (trunc) #\n"
      "r1 = [r7+56]\n"
      "r9 = r8 << 1 #\n"
      "r4 = [r2+0]\n"
      "r13 = r15 - r3 (f) #\n"
      "r5 = [r2+4]\n"
      "if (r8 < r1) goto .Lcached%=\n"
      ".Lbuild%=:\n"
      "r0 = h[++r4=r9] (s)\n"
      "r8 = h[r4+4] (u)\n"
      "r10 = h[++r5=r9] (s)\n"
      "r8 = sextra(r8, p:0, l:16) #\n"
      "r1 = h[r4+2] (u)\n"
      "r11 = r8 - r0 #\n"
      "r4 = h[r4+6] (u)\n"
      "r12 = sextra(r1, p:0, l:16) #\n"
      "[r7+4] = r3\n"
      "r1 = sextra(r4, p:0, l:16)\n"
      "r3 = r12 - r8\n"
      "r0 = r1 - r0\n"
      "r1 = r3 << 1\n"
      "r8 = r0 + r3\n"
      "r0 = itof(r12)\n"
      "r3 = r8 + r1\n"
      "r0 = itof(r11) #\n"
      "[r6+-52] = r0\n"
      "r1 = r11 + r1 #\n"
      "r4 = h[r5+6] (u)\n"
      "r0 = itof(r3) #\n"
      "[r6+-56] = r0\n"
      "r8 = r1 + r3 #\n"
      "r1 = h[r5+4] (u)\n"
      "r0 = sextra(r4, p:0, l:16) #\n"
      "[r6+-64] = r0\n"
      "r11 = sextra(r1, p:0, l:16) #\n"
      "r1 = h[r5+2] (u)\n"
      "r0 = r0 - r10\n"
      "r12 = sextra(r1, p:0, l:16)\n"
      "r1 = r11 - r10\n"
      "r10 = r12 - r11\n"
      "r3 = itof(r12)\n"
      "r11 = r0 + r10\n"
      "r0 = itof(r1) #\n"
      "[r6+-36] = r3\n"
      "r3 = r10 << 1\n"
      "r0 = itof(r8) #\n"
      "[r6+-40] = r0\n"
      "r4 = r11 + r3 #\n"
      "r5 = [r2+32]\n"
      "r0 = r1 + r3 #\n"
      "[r6+-60] = r0\n"
      "r1 = itof(r4) #\n"
      "r2 = [r2+36]\n"
      "r0 = r0 + r4 #\n"
      "[r6+-48] = r1\n"
      "r8 = h[++r2=r9] (s)\n"
      "r0 = itof(r0) #\n"
      "r1 = h[r2+6] (u)\n"
      "r3 = h[++r5=r9] (s)\n"
      "r1 = sextra(r1, p:0, l:16) #\n"
      "r4 = h[r2+4] (u)\n"
      "r1 = r1 - r8 #\n"
      "r2 = h[r2+2] (u)\n"
      "r0 = sextra(r4, p:0, l:16) #\n"
      "[r6+-44] = r0\n"
      "r2 = sextra(r2, p:0, l:16) #\n"
      "r4 = h[r5+6] (u)\n"
      "r8 = r0 - r8\n"
      "r10 = r2 - r0\n"
      "r11 = sextra(r4, p:0, l:16)\n"
      "r0 = r1 + r10\n"
      "r1 = r10 << 1\n"
      "r2 = itof(r2)\n"
      "r0 = r0 + r1\n"
      "r2 = itof(r8) #\n"
      "[r6+-4] = r2\n"
      "r1 = r8 + r1\n"
      "r8 = r11 - r3 #\n"
      "[r6+-8] = r2\n"
      "r10 = r1 + r0 #\n"
      "r1 = h[r5+2] (u)\n"
      "r0 = itof(r0)\n"
      "r1 = sextra(r1, p:0, l:16) #\n"
      "r2 = h[r5+4] (u)\n"
      "r4 = itof(r10)\n"
      "r10 = sextra(r2, p:0, l:16)\n"
      "r0 = itof(r1) #\n"
      "[r6+-16] = r0\n"
      "r11 = r1 - r10\n"
      "r0 = r10 - r3 #\n"
      "[r6+-20] = r0\n"
      "r8 = r8 + r11 #\n"
      "[r6+-12] = r4\n"
      "r10 = r11 << 1\n"
      "r1 = itof(r0) #\n"
      "r2 = [r7+44]\n"
      "r3 = r8 + r10\n"
      "r8 = r0 + r10 #\n"
      "[r6+-24] = r1\n"
      "r0 = itof(r3) #\n"
      "r1 = [r2+4]\n"
      "r8 = r8 + r3 #\n"
      "r3 = [r2+0]\n"
      "r8 = itof(r8) #\n"
      "[r6+-32] = r0\n"
      "r0 = [r7+52]\n"
      "[r6+-28] = r8\n"
      "if (r0 == 0) goto .Lhold%=\n"
      "if (r0 == 8) goto .Llone%=\n"
      "r8 = h[++r3=r9] (s)\n"
      "r0 = h[r3+6] (u)\n"
      "r4 = h[++r1=r9] (s)\n"
      "r0 = sextra(r0, p:0, l:16) #\n"
      "r5 = h[r3+4] (u)\n"
      "r10 = r0 - r8 #\n"
      "r0 = h[r3+2] (u)\n"
      "r3 = sextra(r5, p:0, l:16)\n"
      "r11 = sextra(r0, p:0, l:16)\n"
      "r0 = r3 - r8\n"
      "r5 = itof(r11)\n"
      "r8 = r11 - r3\n"
      "r3 = itof(r0)\n"
      "r11 = r8 << 1 #\n"
      "[r6+12] = r5\n"
      "r8 = r10 + r8 #\n"
      "[r6+8] = r3\n"
      "r0 = r0 + r11 #\n"
      "r3 = h[r1+4] (u)\n"
      "r8 = r8 + r11\n"
      "r10 = sextra(r3, p:0, l:16) #\n"
      "r3 = h[r1+2] (u)\n"
      "r0 = r0 + r8\n"
      "r5 = itof(r8)\n"
      "r8 = sextra(r3, p:0, l:16)\n"
      "r0 = itof(r0) #\n"
      "[r6+0] = r5\n"
      "r1 = itof(r8) #\n"
      "r3 = h[r1+6] (u)\n"
      "r0 = r8 - r10 #\n"
      "[r6+4] = r0\n"
      "r1 = sextra(r3, p:0, l:16) #\n"
      "[r6+28] = r1\n"
      "r8 = r0 << 1\n"
      "r1 = r1 - r4\n"
      "r3 = r10 - r4\n"
      "r0 = r1 + r0\n"
      "r1 = itof(r3) #\n"
      "r4 = [r2+32]\n"
      "r10 = r0 + r8\n"
      "r8 = r3 + r8 #\n"
      "[r6+24] = r1\n"
      "r11 = h[++r4=r9] (s)\n"
      "r0 = r8 + r10\n"
      "r1 = itof(r10) #\n"
      "r3 = h[r4+2] (u)\n"
      "r0 = itof(r0) #\n"
      "r5 = h[r4+4] (u)\n"
      "r8 = sextra(r3, p:0, l:16) #\n"
      "r3 = h[r4+6] (u)\n"
      "r10 = sextra(r5, p:0, l:16) #\n"
      "[r6+20] = r0\n"
      "r12 = sextra(r3, p:0, l:16)\n"
      "r0 = r8 - r10 #\n"
      "[r6+16] = r1\n"
      "r1 = r12 - r11 #\n"
      "r2 = [r2+36]\n"
      "r3 = r10 - r11\n"
      "r1 = r1 + r0\n"
      "r4 = itof(r3)\n"
      "r0 = r0 << 1\n"
      "r4 = itof(r8) #\n"
      "[r6+40] = r4\n"
      "r8 = r3 + r0\n"
      "r10 = r1 + r0 #\n"
      "[r6+44] = r4\n"
      "r11 = h[++r2=r9] (s)\n"
      "r8 = r8 + r10\n"
      "r0 = itof(r10) #\n"
      "r1 = h[r2+6] (u)\n"
      "r3 = itof(r8) #\n"
      "r4 = h[r2+4] (u)\n"
      "r8 = sextra(r1, p:0, l:16) #\n"
      "r1 = h[r2+2] (u)\n"
      "r0 = sextra(r4, p:0, l:16) #\n"
      "[r6+32] = r0\n"
      "r1 = sextra(r1, p:0, l:16)\n"
      "r8 = r8 - r11\n"
      "r10 = r1 - r0\n"
      "r0 = r0 - r11\n"
      "r8 = r8 + r10\n"
      "r10 = r10 << 1 #\n"
      "[r6+36] = r3\n"
      "r2 = itof(r0)\n"
      "r3 = r8 + r10\n"
      "r0 = r0 + r10\n"
      "r2 = itof(r3) #\n"
      "[r6+56] = r2\n"
      "r1 = itof(r1)\n"
      "r0 = r0 + r3 #\n"
      "[r6+48] = r2\n"
      "r0 = itof(r0) #\n"
      "[r6+60] = r1\n"
      "r1 = [r7+52]\n"
      "[r6+52] = r0\n"
      "ifs (r1 < 5) goto .Lheld%=\n"
      "r12 = [r6+-48]\n"
      ".Lsweep%=:\n"
      "r8 = r12 * r13 (f) #\n"
      "r0 = [r6+-44]\n"
      "r0 = r8 - r0 (f) #\n"
      "r1 = [r6+-64]\n"
      "r0 = r0 * r13 (f) #\n"
      "r2 = [r6+-60]\n"
      "r1 = r1 * r13 (f) #\n"
      "r3 = [r6+-40]\n"
      "r1 = r1 - r2 (f) #\n"
      "r2 = [r6+-16]\n"
      "r8 = r0 + r3 (f) #\n"
      "r0 = [r7+32]\n"
      "r9 = r1 * r13 (f) #\n"
      "r1 = [r6+-56]\n"
      "r0 = r13 * r0 (f) #\n"
      "r3 = [r6+-12]\n"
      "r1 = r9 + r1 (f) #\n"
      "r4 = [r6+-36]\n"
      "r5 = r8 * r0 (f) #\n"
      "r2 = [r6+-32]\n"
      "r1 = r1 * r0 (f) #\n"
      "r3 = [r6+-52]\n"
      "r8 = r5 + r4 (f)\n"
      "r9 = r1 + r3 (f) #\n"
      "r1 = [r6+-28]\n"
      "r3 = r8 - r9 (f) #\n"
      "r4 = [r7+-64]\n"
      "r8 = r2 * r13 (f)\n"
      "r2 = r3 * r4 (f) #\n"
      "r3 = [r6+4]\n"
      "r9 = r9 + r2 (f) #\n"
      "r2 = [r6+20]\n"
      "r8 = r8 - r1 (f) #\n"
      "r1 = [r6+-16]\n"
      "r8 = r8 * r13 (f) #\n"
      "r5 = [r6+-24]\n"
      "r1 = r1 * r13 (f) #\n"
      "r2 = [r6+-12]\n"
      "r5 = r8 + r5 (f) #\n"
      "r4 = [r6+0]\n"
      "r8 = r1 - r2 (f) #\n"
      "r1 = [r6+-20]\n"
      "r10 = r5 * r0 (f) #\n"
      "r2 = [r6+20]\n"
      "r8 = r8 * r13 (f) #\n"
      "r5 = [r6+-8]\n"
      "r1 = r10 + r1 (f) #\n"
      "r3 = [r6+32]\n"
      "r8 = r8 + r5 (f) #\n"
      "r5 = [r6+36]\n"
      "r5 = r8 * r0 (f) #\n"
      "r3 = [r6+-4]\n"
      "r4 = r4 * r13 (f) #\n"
      "r2 = [r6+4]\n"
      "r8 = r5 + r3 (f)\n"
      "r2 = r4 - r2 (f) #\n"
      "r3 = [r7+-64]\n"
      "r8 = r8 - r1 (f) #\n"
      "r4 = [r6+8]\n"
      "r10 = r2 * r13 (f)\n"
      "r8 = r8 * r3 (f)\n"
      "r1 = r1 + r8 (f) #\n"
      "r2 = [r6+32]\n"
      "r8 = r10 + r4 (f) #\n"
      "r4 = [r7+-60]\n"
      "r10 = r1 - r9 (f) #\n"
      "r1 = [r6+12]\n"
      "r8 = r8 * r0 (f) #\n"
      "r5 = [r6+16]\n"
      "r10 = r10 * r4 (f) #\n"
      "r4 = [r6+48]\n"
      "r9 = r9 + r10 (f) #\n"
      "r2 = [r6+36]\n"
      "r1 = r8 + r1 (f) #\n"
      "r2 = [r6+32]\n"
      "r8 = r4 * r13 (f) #\n"
      "r4 = [r6+52]\n"
      "r2 = r2 * r13 (f) #\n"
      "r5 = [r6+36]\n"
      "r8 = r8 - r4 (f) #\n"
      "r4 = [r6+20]\n"
      "r10 = r2 - r5 (f) #\n"
      "r2 = [r6+56]\n"
      "r8 = r8 * r13 (f) #\n"
      "r5 = [r6+40]\n"
      "r10 = r10 * r13 (f) #\n"
      "r4 = [r6+16]\n"
      "r2 = r8 + r2 (f)\n"
      "r8 = r10 + r5 (f) #\n"
      "r5 = [r6+20]\n"
      "r10 = r2 * r0 (f) #\n"
      "r2 = [r6+44]\n"
      "r3 = r8 * r0 (f) #\n"
      "r5 = [r6+60]\n"
      "r4 = r4 * r13 (f) #\n"
      "r2 = [r6+20]\n"
      "r8 = r10 + r5 (f) #\n"
      "r5 = [r6+44]\n"
      "r10 = r4 - r2 (f)\n"
      "r2 = r3 + r5 (f) #\n"
      "r3 = [r6+24]\n"
      "r10 = r10 * r13 (f)\n"
      "r8 = r8 - r2 (f) #\n"
      "r4 = [r7+-64]\n"
      "r10 = r10 + r3 (f)\n"
      "r8 = r8 * r4 (f) #\n"
      "r3 = [r6+28]\n"
      "r0 = r10 * r0 (f)\n"
      "r10 = r0 + r3 (f)\n"
      "r10 = r10 - r1 (f)\n"
      "r8 = r2 + r8 (f)\n"
      "r0 = r10 * r4 (f) #\n"
      "r2 = [r7+28]\n"
      "r10 = r1 + r0 (f)\n"
      "r0 = r2 + 4 #\n"
      "r1 = [r7+-60]\n"
      "r3 = r8 - r10 (f) #\n"
      "r4 = [r7+20]\n"
      "r8 = r3 * r1 (f) #\n"
      "[r7+28] = r0\n"
      "r0 = r10 + r8 (f) #\n"
      "r1 = [r7+24]\n"
      "r0 = r0 - r9 (f) #\n"
      "r3 = [r7+-56]\n"
      "r8 = r1 + 4 #\n"
      "r5 = [r7+-40]\n"
      "r10 = r0 * r3 (f)\n"
      "r0 = r9 + r10 (f) #\n"
      "r3 = [r7+-52]\n"
      "r9 = r0 - r4 (f) #\n"
      "r4 = [r7+16]\n"
      "r10 = r3 + r5 (f) #\n"
      "r3 = [r7+-28]\n"
      "r9 = r9 - r4 (f) #\n"
      "r5 = [r7+12]\n"
      "r11 = r10 - r3 (f) #\n"
      "[r7+20] = r0\n"
      "r0 = r9 * r5 (f) #\n"
      "r5 = [r7+-16]\n"
      "r0 = r4 + r0 (f) #\n"
      "r4 = [r7+8]\n"
      "r9 = r11 * r5 (f) #\n"
      "r5 = [r7+-36]\n"
      "r0 = r0 * r4 (f) #\n"
      "[r7+16] = r0\n"
      "r3 = r3 + r9 (f) #\n"
      "r4 = [r7+-48]\n"
      "r0 = r0 + 0x2800000 #\n"
      "[r1+0] = r0\n"
      "r9 = r4 + r5 (f) #\n"
      "r1 = [r7+-12]\n"
      "r0 = ftoi(r0) (trunc) #\n"
      "r4 = [r7+-32]\n"
      "r11 = r3 - r1 (f) #\n"
      "r1 = [r7+36]\n"
      "r0 = itof(r0) #\n"
      "r5 = [r7+-44]\n"
      "r0 = r0 * r1 (f) #\n"
      "r1 = [r7+-24]\n"
      "r4 = r5 + r4 (f) #\n"
      "r5 = [r7+-16]\n"
      "r0 = r9 - r1 (f) #\n"
      "[r2+0] = r0\n"
      "r0 = r0 * r5 (f) #\n"
      "r2 = [r7+-20]\n"
      "[r7+24] = r8\n"
      "if (r8 == r14) goto .Ldone%=\n"
      "r8 = r1 + r0 (f) #\n"
      "r0 = [r7+-8]\n"
      "r1 = r4 - r2 (f) #\n"
      "[r7+-44] = r4\n"
      "r0 = r8 - r0 (f) #\n"
      "r4 = [r7+60]\n"
      "r1 = r1 * r5 (f) #\n"
      "[r7+-28] = r3\n"
      "if (r4 != 0) goto .Lbend%=\n"
      ".Lbend_back%=:\n"
      "r1 = r2 + r1 (f) #\n"
      "r2 = [r7+-4]\n"
      "r3 = umax(r11, r0) #\n"
      "r4 = [r7+0]\n"
      "r1 = r1 - r2 (f) #\n"
      "[r7+-20] = r1\n"
      "r15 = r15 + r4 (f) #\n"
      "r2 = [r7+4]\n"
      "r1 = umax(r3, r1) #\n"
      "[r7+-56] = r1\n"
      "r13 = r15 - r2 (f) #\n"
      "[r7+-60] = r0\n"
      "r0 = umax(r1, r13) #\n"
      "r2 = [r7+40]\n"
      "[r7+-64] = r11\n"
      "[r7+-24] = r8\n"
      "[r7+-48] = r9\n"
      "[r7+-52] = r10\n"
      "if (r0 < r2) goto .Lsweep%=\n"
      "r0 = 0x43000000\n"
      "if (r1 < r2) goto .Lstep%=\n"
      "goto .Llocate%=\n"
      ".Lheld%=:\n"
      "r12 = [r6+-32]\n"
      "r11 = [r7+32]\n"
      ".Lheld_frame%=:\n"
      "r0 = r12 * r13 (f) #\n"
      "r1 = [r6+-28]\n"
      "r8 = r13 * r11 (f) #\n"
      "r2 = [r6+-48]\n"
      "r9 = r0 - r1 (f) #\n"
      "r0 = [r6+-44]\n"
      "r9 = r9 * r13 (f) #\n"
      "r1 = [r6+-24]\n"
      "r10 = r2 * r13 (f) #\n"
      "r2 = [r6+-12]\n"
      "r9 = r9 + r1 (f) #\n"
      "r1 = [r6+-16]\n"
      "r10 = r10 - r0 (f) #\n"
      "r0 = [r6+-20]\n"
      "r9 = r9 * r8 (f) #\n"
      "r3 = [r6+4]\n"
      "r4 = r10 * r13 (f) #\n"
      "r5 = [r6+-40]\n"
      "r0 = r9 + r0 (f) #\n"
      "r2 = [r6+-64]\n"
      "r9 = r4 + r5 (f) #\n"
      "r4 = [r6+0]\n"
      "r5 = r9 * r8 (f) #\n"
      "r2 = [r6+-36]\n"
      "r4 = r4 * r13 (f) #\n"
      "r1 = [r6+-12]\n"
      "r2 = r5 + r2 (f) #\n"
      "r5 = [r6+20]\n"
      "r9 = r4 - r3 (f) #\n"
      "r3 = [r6+16]\n"
      "r9 = r9 * r13 (f) #\n"
      "r4 = [r6+8]\n"
      "r10 = r3 * r13 (f) #\n"
      "r3 = [r6+-64]\n"
      "r9 = r9 + r4 (f) #\n"
      "r4 = [r6+-60]\n"
      "r5 = r10 - r5 (f) #\n"
      "r1 = [r6+12]\n"
      "r3 = r9 * r8 (f)\n"
      "r5 = r5 * r13 (f) #\n"
      "r4 = [r6+24]\n"
      "r1 = r3 + r1 (f) #\n"
      "r3 = [r6+-60]\n"
      "r9 = r5 + r4 (f) #\n"
      "r4 = [r6+-64]\n"
      "r9 = r9 * r8 (f) #\n"
      "r5 = [r6+28]\n"
      "r10 = r4 * r13 (f) #\n"
      "r4 = [r6+-16]\n"
      "r5 = r9 + r5 (f) #\n"
      "r4 = [r6+-12]\n"
      "r9 = r10 - r3 (f) #\n"
      "r3 = [r7+-64]\n"
      "r10 = r5 - r1 (f) #\n"
      "r5 = [r6+32]\n"
      "r9 = r9 * r13 (f) #\n"
      "r5 = [r6+52]\n"
      "r3 = r10 * r3 (f) #\n"
      "r5 = [r6+-56]\n"
      "r10 = r1 + r3 (f) #\n"
      "r1 = [r6+32]\n"
      "r9 = r9 + r5 (f) #\n"
      "r3 = [r6+48]\n"
      "r5 = r9 * r8 (f) #\n"
      "r4 = [r6+-52]\n"
      "r9 = r1 * r13 (f) #\n"
      "r1 = [r6+36]\n"
      "r4 = r5 + r4 (f) #\n"
      "r5 = [r6+-16]\n"
      "r1 = r9 - r1 (f)\n"
      "r9 = r2 - r4 (f) #\n"
      "r2 = [r7+-64]\n"
      "r1 = r1 * r13 (f) #\n"
      "r3 = [r6+-12]\n"
      "r9 = r9 * r2 (f) #\n"
      "r2 = [r6+40]\n"
      "r4 = r4 + r9 (f)\n"
      "r1 = r1 + r2 (f)\n"
      "r1 = r1 * r8 (f) #\n"
      "r2 = [r6+44]\n"
      "r5 = r5 * r13 (f)\n"
      "r9 = r1 + r2 (f) #\n"
      "r1 = [r6+48]\n"
      "r2 = r5 - r3 (f) #\n"
      "r3 = [r6+52]\n"
      "r1 = r1 * r13 (f)\n"
      "r2 = r2 * r13 (f) #\n"
      "r5 = [r6+-8]\n"
      "r1 = r1 - r3 (f)\n"
      "r2 = r2 + r5 (f)\n"
      "r1 = r1 * r13 (f) #\n"
      "r3 = [r6+56]\n"
      "r2 = r2 * r8 (f) #\n"
      "r5 = [r6+-4]\n"
      "r1 = r1 + r3 (f)\n"
      "r2 = r2 + r5 (f)\n"
      "r1 = r1 * r8 (f) #\n"
      "r3 = [r6+60]\n"
      "r8 = r2 - r0 (f) #\n"
      "r2 = [r7+-64]\n"
      "r1 = r1 + r3 (f)\n"
      "r3 = r8 * r2 (f)\n"
      "r1 = r1 - r9 (f)\n"
      "r8 = r0 + r3 (f)\n"
      "r0 = r1 * r2 (f)\n"
      "r8 = r8 - r4 (f) #\n"
      "r1 = [r7+-60]\n"
      "r0 = r9 + r0 (f)\n"
      "r8 = r8 * r1 (f)\n"
      "r0 = r0 - r10 (f)\n"
      "r0 = r0 * r1 (f)\n"
      "r8 = r4 + r8 (f) #\n"
      "r1 = [r7+24]\n"
      "r0 = r10 + r0 (f)\n"
      "r9 = r0 - r8 (f) #\n"
      "r0 = [r7+-56]\n"
      "r2 = r1 + 4\n"
      "r9 = r9 * r0 (f) #\n"
      "r0 = [r7+20]\n"
      "r3 = r8 + r9 (f) #\n"
      "r4 = [r7+16]\n"
      "r0 = r3 - r0 (f)\n"
      "r8 = r0 - r4 (f) #\n"
      "r0 = [r7+12]\n"
      "r0 = r8 * r0 (f) #\n"
      "r5 = [r7+28]\n"
      "r0 = r4 + r0 (f) #\n"
      "r4 = [r7+8]\n"
      "r3 = r5 + 4 #\n"
      "[r7+20] = r3\n"
      "r4 = r0 * r4 (f) #\n"
      "[r7+24] = r2\n"
      "r8 = r4 + 0x2800000 #\n"
      "[r1+0] = r4\n"
      "r1 = ftoi(r8) (trunc) #\n"
      "[r7+28] = r3\n"
      "r8 = itof(r1) #\n"
      "r1 = [r7+36]\n"
      "r8 = r8 * r1 (f) #\n"
      "[r7+16] = r0\n"
      "[r5+0] = r8\n"
      "r0 = [r7+0]\n"
      "if (r2 == r14) goto .Ldone%=\n"
      "r15 = r15 + r0 (f) #\n"
      "r0 = [r7+4]\n"
      "r13 = r15 - r0 (f) #\n"
      "r0 = [r7+40]\n"
      "if (r13 < r0) goto .Lheld_frame%=\n"
      "r0 = 0x43000000 #\n"
      "r6 = [r7+-40]\n"
      "goto .Lstep%=\n"
      ".Llone%=:\n"
      "r12 = [r6+-32]\n"
      ".Llone_frame%=:\n"
      "r8 = r12 * r13 (f) #\n"
      "r0 = [r6+-28]\n"
      "r8 = r8 - r0 (f) #\n"
      "r0 = [r6+-16]\n"
      "r1 = r8 * r13 (f) #\n"
      "r2 = [r6+-24]\n"
      "r0 = r0 * r13 (f) #\n"
      "r3 = [r6+-48]\n"
      "r1 = r1 + r2 (f) #\n"
      "r2 = [r6+-12]\n"
      "r8 = r3 * r13 (f) #\n"
      "r3 = [r6+-44]\n"
      "r0 = r0 - r2 (f)\n"
      "r8 = r8 - r3 (f) #\n"
      "r2 = [r6+-8]\n"
      "r9 = r0 * r13 (f) #\n"
      "r0 = [r6+-40]\n"
      "r8 = r8 * r13 (f) #\n"
      "r3 = [r7+32]\n"
      "r2 = r9 + r2 (f) #\n"
      "r4 = [r6+-64]\n"
      "r9 = r13 * r3 (f) #\n"
      "r3 = [r6+-60]\n"
      "r0 = r8 + r0 (f) #\n"
      "r5 = [r6+-20]\n"
      "r2 = r2 * r9 (f) #\n"
      "r4 = [r6+-4]\n"
      "r1 = r1 * r9 (f) #\n"
      "r3 = [r6+-36]\n"
      "r2 = r2 + r4 (f) #\n"
      "r4 = [r6+-64]\n"
      "r1 = r1 + r5 (f)\n"
      "r4 = r4 * r13 (f) #\n"
      "r5 = [r6+-60]\n"
      "r0 = r0 * r9 (f)\n"
      "r4 = r4 - r5 (f) #\n"
      "r5 = [r7+-64]\n"
      "r0 = r0 + r3 (f) #\n"
      "r3 = [r6+-56]\n"
      "r4 = r4 * r13 (f)\n"
      "r8 = r2 - r1 (f)\n"
      "r10 = r4 + r3 (f)\n"
      "r8 = r8 * r5 (f) #\n"
      "r2 = [r6+-52]\n"
      "r3 = r10 * r9 (f)\n"
      "r2 = r3 + r2 (f)\n"
      "r9 = r0 - r2 (f)\n"
      "r0 = r9 * r5 (f) #\n"
      "r3 = [r7+20]\n"
      "r1 = r1 + r8 (f) #\n"
      "r4 = [r7+28]\n"
      "r8 = r2 + r0 (f) #\n"
      "r0 = [r7+16]\n"
      "r2 = r4 + 4 #\n"
      "r5 = [r7+-60]\n"
      "r9 = r1 - r8 (f) #\n"
      "r1 = [r7+-52]\n"
      "r9 = r9 * r5 (f) #\n"
      "r5 = [r7+-40]\n"
      "r2 = r8 + r9 (f) #\n"
      "[r7+28] = r2\n"
      "r8 = r1 + r5 (f) #\n"
      "r1 = [r7+-28]\n"
      "r9 = r2 - r3 (f) #\n"
      "r3 = [r7+-16]\n"
      "r10 = r8 - r1 (f) #\n"
      "r5 = [r7+12]\n"
      "r9 = r9 - r0 (f) #\n"
      "[r7+20] = r2\n"
      "r10 = r10 * r3 (f) #\n"
      "r2 = [r7+-48]\n"
      "r5 = r9 * r5 (f)\n"
      "r9 = r1 + r10 (f) #\n"
      "r1 = [r7+-36]\n"
      "r0 = r0 + r5 (f) #\n"
      "r5 = [r7+8]\n"
      "r10 = r2 + r1 (f) #\n"
      "r1 = [r7+24]\n"
      "r0 = r0 * r5 (f) #\n"
      "[r7+16] = r0\n"
      "r2 = r1 + 4 #\n"
      "r5 = [r7+-12]\n"
      "r11 = r0 + 0x2800000 #\n"
      "[r1+0] = r0\n"
      "r0 = ftoi(r11) (trunc) #\n"
      "[r7+24] = r2\n"
      "r11 = r9 - r5 (f) #\n"
      "r1 = [r7+36]\n"
      "r0 = itof(r0) #\n"
      "r5 = [r7+-24]\n"
      "r0 = r0 * r1 (f) #\n"
      "r1 = [r7+-44]\n"
      "r0 = r10 - r5 (f) #\n"
      "[r4+0] = r0\n"
      "r0 = r0 * r3 (f) #\n"
      "r4 = [r7+-32]\n"
      "if (r2 == r14) goto .Ldone%=\n"
      "r1 = r1 + r4 (f) #\n"
      "r2 = [r7+-20]\n"
      "r0 = r5 + r0 (f) #\n"
      "r4 = [r7+-8]\n"
      "r1 = r1 - r2 (f) #\n"
      "[r7+-44] = r1\n"
      "r4 = r0 - r4 (f) #\n"
      "r5 = [r7+60]\n"
      "r0 = r1 * r3 (f) #\n"
      "[r7+-24] = r0\n"
      "if (r5 != 0) goto .Lbend_lone%=\n"
      ".Lbend_lone_back%=:\n"
      "r0 = r2 + r0 (f) #\n"
      "r1 = [r7+-4]\n"
      "r2 = umax(r11, r4) #\n"
      "r3 = [r7+0]\n"
      "r1 = r0 - r1 (f) #\n"
      "r5 = [r7+4]\n"
      "[r7+-28] = r9\n"
      "r15 = r15 + r3 (f) #\n"
      "[r7+-56] = r1\n"
      "r9 = umax(r2, r1) #\n"
      "[r7+-20] = r0\n"
      "r13 = r15 - r5 (f) #\n"
      "[r7+-60] = r4\n"
      "r0 = umax(r9, r13) #\n"
      "r1 = [r7+40]\n"
      "[r7+-64] = r11\n"
      "[r7+-48] = r10\n"
      "[r7+-52] = r8\n"
      "if (r0 < r1) goto .Llone_frame%=\n"
      "r0 = 0x43000000\n"
      "if (r9 < r1) goto .Lstep%=\n"
      "goto .Llocate%=\n"
      ".Lwrap%=:\n"
      "r15 = r15 - r0 (f)\n"
      "goto .Lwrapped%=\n"
      ".Lbend%=:\n"
      "[--sp] = {r3-r0}\n"
      "r0 = [r7+0]\n"
      "r1 = [r7+60]\n"
      "r0 = r0 + r1 (f)\n"
      "r1 = 0x48000000\n"
      "r1 = r0 * r1 (f)\n"
      "r2 = 0x3F800000\n"
      "r1 = r2 / r1 (f)\n"
      "[r7+0] = r0\n"
      "r3 = 0x42F33333\n"
      "r3 = r3 - r0 (f)\n"
      "r1 = r1 * r3 (f)\n"
      "[r7+8] = r1\n"
      "r0 = fmin(r0, r2)\n"
      "[r7+12] = r0\n"
      "{r3-r0} = [sp++]\n"
      "goto .Lbend_back%=\n"
      ".Lbend_lone%=:\n"
      "[--sp] = {r3-r0}\n"
      "r0 = [r7+0]\n"
      "r1 = [r7+60]\n"
      "r0 = r0 + r1 (f)\n"
      "r1 = 0x48000000\n"
      "r1 = r0 * r1 (f)\n"
      "r2 = 0x3F800000\n"
      "r1 = r2 / r1 (f)\n"
      "[r7+0] = r0\n"
      "r3 = 0x42F33333\n"
      "r3 = r3 - r0 (f)\n"
      "r1 = r1 * r3 (f)\n"
      "[r7+8] = r1\n"
      "r0 = fmin(r0, r2)\n"
      "[r7+12] = r0\n"
      "{r3-r0} = [sp++]\n"
      "goto .Lbend_lone_back%=\n"
      ".Ldone%=:\n"
      : "+r"(phase), "+r"(cells)
      : "r"(end), "r"(center)
      : "r0", "r1", "r2", "r3", "r4", "r5", "r8", "r9", "r10", "r11", "r12",
        "r13", "memory", "cc");

  // Keep the state. A resting run has not changed the targets and the pitch.
  {
    register float* const to __asm__("r4") = &phase_;
    __asm__ volatile(
        "r0 = [r7+16]\n"
        "r1 = [r7+20]\n"
        "[r4+48] = r0\n"
        "[r4+52] = r1\n"
        "r0 = [r7+-52]\n"
        "r1 = [r7+-48]\n"
        "[r4+28] = r0\n"
        "[r4+32] = r1\n"
        "r0 = [r7+-44]\n"
        "r1 = [r7+-28]\n"
        "[r4+36] = r0\n"
        "[r4+16] = r1\n"
        "r0 = [r7+-24]\n"
        "r1 = [r7+-20]\n"
        "[r4+20] = r0\n"
        "[r4+24] = r1\n"
        "r0 = [r7+0]\n"
        "r1 = r15\n"
        "[r4+0] = r1\n"
        "[r4+40] = r0\n"
        : : "r"(to), "r"(center), "r"(phase) : "r0", "r1", "memory");
  }
}

#else

namespace {

// One table step of one wave. The four int16 samples yield exactly
// representable doubled coefficients. Carry that factor of two through
// Horner's first two rounded stages, then remove it in the third product.
// This also holds for full-range user waves.
struct Cubic {
  float a2, b2, c2, x0;

  inline __attribute__((always_inline)) void Load(const int16_t* wave) {
    const int xm1 = wave[0];
    const int s0 = wave[1];
    const int s1 = wave[2];
    const int s2 = wave[3];
    const int v = s0 - s1;
    const int twice_v = 2 * v;
    const int c = s1 - xm1;
    const int a = (s2 - xm1) + v + twice_v;
    const int b = c + twice_v + a;
    a2 = static_cast<float>(a);
    b2 = static_cast<float>(b);
    c2 = static_cast<float>(c);
    x0 = static_cast<float>(s0);
  }

  inline __attribute__((always_inline)) float Read(
      float f, float half_f, float bias = 0.0f) const {
    WAVETABLE_EXACT_FP
    const float result = ((a2 * f - b2) * f + c2) * half_f;
    return (result + x0) - bias;
  }
};

// The two neighbors in X, at two positions in Y.
struct Plane {
  Cubic w00, w10, w01, w11;

  inline __attribute__((always_inline)) void Load(
      const int16_t* const* waves, int p) {
    w00.Load(waves[0] + p);
    w10.Load(waves[1] + p);
    w01.Load(waves[8] + p);
    w11.Load(waves[9] + p);
  }

  // Interpolate each wave before mixing the neighbors, even at a fixed
  // position. Pre-mixing the tables can cross an AUX quantization boundary.
  inline __attribute__((always_inline)) float Read(
      float f, float half_f, float x, float y) const {
    const float l0 = w00.Read(f, half_f);
    const float a = Mac(l0, w10.Read(f, half_f, l0), x);
    const float l1 = w01.Read(f, half_f);
    const float b = Mac(l1, w11.Read(f, half_f, l1), x, a);
    return Mac(a, b, y);
  }
};

}  // namespace

// Two adjacent planes, blended in Z.
static inline __attribute__((always_inline)) float ReadPlanes(
    const Plane& low, const Plane& high,
    float f, float half_f, float x, float y, float z) {
  const float mix = low.Read(f, half_f, x, y);
  return Mac(mix, high.Read(f, half_f, x, y) - mix, z);
}

// Whether a position left the unit cell starting at its integral part. The
// bit pattern of a negative difference compares above that of one.
static inline uint32_t Outside(float fractional) {
  uint32_t bits;
  __builtin_memcpy(&bits, &fractional, sizeof(bits));
  return bits >= 0x3f800000u;
}

// The cubics of the surrounding waves only change with the table step or the
// cell of the map. Below one table step per frame, consecutive frames share
// them. A held run also shares the weights, gain and cutoff.
template<bool moving>
inline __attribute__((always_inline)) void WavetableEngine::RenderRun(
    const Ramp& ramp, float* out, float* aux, size_t size) {
  WAVETABLE_EXACT_FP
  float f0 = previous_f0_;
  float x_target = previous_x_;
  float y_target = previous_y_;
  float z_target = previous_z_;
  float x_lp = x_lp_;
  float y_lp = y_lp_;
  float z_lp = z_lp_;
  float phase = phase_;
  Differentiator difference = diff_out_;
  const float f0_step = ramp.f0;
  const float x_step = ramp.x;
  const float y_step = ramp.y;
  const float z_step = ramp.z;
  const float lp_coefficient = ramp.lp_coefficient;
  int bend = moving && ramp.bend;
#if defined(__clang__)
  // Test the flag in the loop. Do not compare the frequencies again.
  __asm__("" : "+r"(bend));
#endif

  float gain = DifferenceGain(f0);
  float cutoff = FiniteMin(f0, 1.0f);
  int zi;
  Plane low;
  Plane high;
  float x_integral, y_integral, z_integral;
  float x, y, z, f;
  const int16_t* const* waves;
  const auto advance = [&]() __attribute__((always_inline)) {
    WAVETABLE_EXACT_FP
    if (moving) {
      if (__builtin_expect(bend, 0)) {
        f0 += f0_step;
        gain = DifferenceGain(f0);
        cutoff = FiniteMin(f0, 1.0f);
      }
      x_target += x_step;
      y_target += y_step;
      z_target += z_step;
      x_lp = Mac(x_lp, x_target - x_lp, lp_coefficient);
      y_lp = Mac(y_lp, y_target - y_lp, lp_coefficient);
      z_lp = Mac(z_lp, z_target - z_lp, lp_coefficient);
    }
    phase += f0;
  };
  const auto locate = [&]() __attribute__((always_inline)) {
    WAVETABLE_EXACT_FP
    const int xi = static_cast<int>(x_lp);
    const int yi = static_cast<int>(y_lp);
    zi = static_cast<int>(z_lp);
    x_integral = static_cast<float>(xi);
    y_integral = static_cast<float>(yi);
    z_integral = static_cast<float>(zi);
    x = x_lp - x_integral;
    y = y_lp - y_integral;
    z = z_lp - z_integral;
    if (__builtin_expect(static_cast<unsigned>(zi) > 7u, 0)) {
      zi = zi < 0 ? 0 : 7;
    }
    waves = data_->map + (zi < kNumBanks ? zi + 1 : 2 * kNumBanks - zi) *
        kMapStride + yi * 8 + xi;
  };

  float p_integral;
  advance();
cell:
  locate();
  while (true) {
    if (__builtin_expect(phase >= kTableSizeF, 0)) phase -= kTableSizeF;
    const int p = static_cast<int>(phase);
    p_integral = static_cast<float>(p);
    f = phase - p_integral;
    low.Load(waves, p);
    // The two middle banks of the folded map are the same.
    if (zi != kNumBanks - 1) {
      high.Load(waves + (zi < kNumBanks ? kMapStride : -kMapStride), p);
    }
    do {
      const float half_f = f * 0.5f;
      float mix;
      // The held middle position needs only the low plane. A sweep
      // usually visits two different planes.
      if (__builtin_expect(zi != kNumBanks - 1, moving)) {
        mix = ReadPlanes(low, high, f, half_f, x, y, z);
      } else {
        mix = low.Read(f, half_f, x, y);
      }
      mix = difference.Process(cutoff, mix) * gain;
      *out++ = mix;
      if (__builtin_expect(aux != NULL, 1)) {
        int quantized = static_cast<int>(mix * 32.0f);
        *aux++ = static_cast<float>(quantized) / 32.0f;
      }
      if (__builtin_expect(!--size, 0)) goto done;
      advance();
      f = phase - p_integral;
      if (moving) {
        x = x_lp - x_integral;
        y = y_lp - y_integral;
        z = z_lp - z_integral;
        // Test all three axes before branching. A single cell change
        // invalidates both sets of cubic coefficients.
        if (__builtin_expect(Outside(x) | Outside(y) | Outside(z), 0)) {
          goto cell;
        }
      }
      // The end of the table is also the end of a step.
    } while (f < 1.0f);
  }

done:
  phase_ = phase;
  diff_out_ = difference;
  if (moving) {
    previous_f0_ = f0;
    previous_x_ = x_target;
    previous_y_ = y_target;
    previous_z_ = z_target;
    x_lp_ = x_lp;
    y_lp_ = y_lp;
    z_lp_ = z_lp;
  }
}

inline __attribute__((always_inline)) void WavetableEngine::RenderLoops(
    const Ramp& ramp, bool moving, float* out, float* aux, size_t size) {
  if (moving) {
    RenderRun<true>(ramp, out, aux, size);
  } else {
    RenderRun<false>(ramp, out, aux, size);
  }
}

void WavetableEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  if (!size) return;
  const float f0 = NoteToFrequency(parameters.note);
  
  float x = x_pre_lp_;
  float y = y_pre_lp_;
  float z = z_pre_lp_;
  ONE_POLE(x, parameters.timbre * 6.9999f, 0.2f);
  ONE_POLE(y, parameters.morph * 6.9999f, 0.2f);
  ONE_POLE(z, parameters.harmonics * 6.9999f, 0.05f);
  steady = false;
  const bool still = Stationary(x_pre_lp_, x) &&
      Stationary(y_pre_lp_, y) && Stationary(z_pre_lp_, z);
  x_pre_lp_ = x;
  y_pre_lp_ = y;
  z_pre_lp_ = z;
  
  const float quantization = FiniteMin(FiniteMax(z - 3.0f, 0.0f), 1.0f);
  const float lp_coefficient = FiniteMin(
      FiniteMax(2.0f * f0 * (4.0f - 3.0f * quantization), 0.01f), 0.1f);
  
  if (quantization > 0.0f) {
    x = Quantize(x, quantization);
    y = Quantize(y, quantization);
    z = Quantize(z, quantization);
  }
  if (parameters.skip & ENGINE_SKIP_AUX) aux = NULL;

  const float frames = static_cast<float>(size);
  // Keep phase and frequency in table samples. The exact factor 128
  // cancels between numerator and denominator of the gain.
  // The settled pitch is that of the divided step, to the last bit.
  const float f0_step =
      (f0 * kTableSizeF - previous_f0_) / frames;
  const float x_step = (x - previous_x_) / frames;
  const float y_step = (y - previous_y_) / frames;
  const float z_step = (z - previous_z_) / frames;

  // A first step that rounds back to its input repeats for the whole run.
  const bool bend = !Stationary(previous_f0_, previous_f0_ + f0_step);
  const bool moving = bend ||
      !Stationary(previous_x_, previous_x_ + x_step) ||
      !Stationary(previous_y_, previous_y_ + y_step) ||
      !Stationary(previous_z_, previous_z_ + z_step) ||
      !Stationary(x_lp_, Mac(x_lp_, previous_x_ - x_lp_, lp_coefficient)) ||
      !Stationary(y_lp_, Mac(y_lp_, previous_y_ - y_lp_, lp_coefficient)) ||
      !Stationary(z_lp_, Mac(z_lp_, previous_z_ - z_lp_, lp_coefficient));
  if (!moving) steady = still;

  const Ramp ramp = { f0_step, x_step, y_step, z_step, lp_coefficient, bend };
  RenderLoops(ramp, moving, out, aux, size);
}

#endif  // FM1_TOOLCHAIN_PI32V2_LLVM

}  // namespace plaits
