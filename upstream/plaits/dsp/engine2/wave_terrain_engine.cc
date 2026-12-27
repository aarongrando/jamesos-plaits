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
// Wave terrain synthesis.

#include "plaits/dsp/engine2/wave_terrain_engine.h"

#include <cmath>
#include <algorithm>

#include "plaits/dsp/oscillator/wavetable_oscillator.h"

namespace plaits {

using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void WaveTerrainEngine::Init(BufferAllocator* allocator) {
  steady = true;
  path_.x = 1.0f;
  path_.y = 0.0f;
  path_.epsilon = 0.0f;
  path_.radius = 0.0f;
  offset_ = 0.0f;
  terrain_ = 0.0f;
  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize * 4);
  user_terrain_ = NULL;
}

PLAITS_COLD_INIT_ATTR void WaveTerrainEngine::Reset() {
  
}

PLAITS_COMPACT static __attribute__((noinline)) float TerrainLookup(
    float x, float y, const int8_t* terrain) {
  const int terrain_size = 64;
  const float value_scale = 1.0f / 128.0f;
  const float coord_scale = float(terrain_size - 2) * 0.5f;

  x = (x + 1.0f) * coord_scale;
  y = (y + 1.0f) * coord_scale;

  // A rapid radius change can carry the trajectory beyond the user
  // surface. Keep both neighbors of each bilinear lookup in the grid.
  MAKE_INTEGRAL_FRACTIONAL(x);
  MAKE_INTEGRAL_FRACTIONAL(y);
  if (static_cast<unsigned>(x_integral) > terrain_size - 2) {
    x_integral = x_integral < 0 ? 0 : terrain_size - 2;
    x_fractional = x < 0.0f ? 0.0f : 1.0f;
  }
  if (static_cast<unsigned>(y_integral) > terrain_size - 2) {
    y_integral = y_integral < 0 ? 0 : terrain_size - 2;
    y_fractional = y < 0.0f ? 0.0f : 1.0f;
  }

  float xy[2];
  
  terrain += y_integral * terrain_size;
  xy[0] = InterpolateWave(terrain, x_integral, x_fractional);
  terrain += terrain_size;
  xy[1] = InterpolateWave(terrain, x_integral, x_fractional);
  return (xy[0] + (xy[1] - xy[0]) * y_fractional) * value_scale;
}

template<typename T>
inline float InterpolateIntegratedWave(
    const T* table,
    int32_t index_integral,
    float index_fractional) {
  float a = static_cast<float>(table[index_integral]);
  float b = static_cast<float>(table[index_integral + 1]);
  float c = static_cast<float>(table[index_integral + 2]);
  float t = index_fractional;
  return (b - a) + (c - b - b + a) * t;
}

// The wavetables are stored in integrated form. Either we directly use the
// integrated data (which can have large variations in amplitude), or we
// differentiate it on the fly to recover the original waveform. This second
// option can be noisier, and it would ideally need a low pass-filter.

#define DIFFERENTIATE_WAVE_DATA

const int kBankSamples = 64 * (128 + 4);
#ifdef DIFFERENTIATE_WAVE_DATA
const float kTerrainScale = 1.0f / 1024.0f;
#else
const float kTerrainScale = 1.0f / 32768.0f;
#endif

// Keep the overshoot path out of the per-sample lookup.
PLAITS_COMPACT static __attribute__((noinline)) float TerrainEdge(
    int offset, float sample) {
  const int rows = 3 * 64;
  const int table_size = 128;
  const int table_size_full = table_size + 4;
  const int end_row = offset < 0 ? 0 : rows - 1;
  const int16_t* last = wav_integrated_waves + end_row * table_size_full;
  const float position = min(max(sample, 0.0f), float(table_size));
  MAKE_INTEGRAL_FRACTIONAL(position);
  // The edge always uses differentiated data, even in integrated mode.
  return InterpolateIntegratedWave(last, position_integral, position_fractional) *
      ((1.0f / 1024.0f) / kTerrainScale);
}

// Lookup from the wavetable data re-interpreted as a terrain. :facepalm:
inline __attribute__((always_inline)) float TerrainLookupWT(
    float x, float y, int bank_offset) {
  const int table_size = 128;
  const int table_size_full = table_size + 4;  // Includes 4 wrapped samples
  const int num_waves = 64;
  const float sample = (y + 1.0f) * (0.5f * float(table_size));
  const float wt = (x + 1.0f) * (0.5f * float(num_waves - 1));
  
  MAKE_INTEGRAL_FRACTIONAL(sample);
  MAKE_INTEGRAL_FRACTIONAL(wt);

  // A transition can overshoot either end of the three-bank table.
  // Preserve all in-bounds reads, including those across bank boundaries.
  // Check both three-sample stencils before constructing their pointers.
  const int rows = 3 * num_waves;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Scale the row once for both adjacent banks. Finish converting
  // the coordinates before either three-sample stencil is loaded.
  int start = wt_integral * table_size_full;
  __asm__("" : "+r"(start));
  start += bank_offset;
  const int offset = start + sample_integral;
  __asm__("" : : "r"(sample_fractional), "r"(wt_fractional));
#else
  const int start = bank_offset + wt_integral * table_size_full;
  const int offset = start + sample_integral;
#endif
  if (__builtin_expect(static_cast<unsigned>(offset) >
                       (rows - 1) * table_size_full - 3, 0)) {
    return TerrainEdge(offset, sample);
  }
  const int16_t* waves = wav_integrated_waves + offset;
  
#if defined(DIFFERENTIATE_WAVE_DATA) && defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // Differences of three int16 samples fit exactly in both int32 and float.
  const int16_t* a = waves;
  // Address the six samples from one base register.

  const int16_t* b = a + table_size_full;
  const int d = int(a[1]) - a[0];
  const int dd = int(a[2]) - a[1] - d;
  const int e = int(b[1]) - b[0];
  const int de = int(b[2]) - b[1] - e;
  const float low = float(d) + float(dd) * sample_fractional;
  const float high = float(e) + float(de) * sample_fractional;
  return low + (high - low) * wt_fractional;
#else
  float xy[2];
#ifdef DIFFERENTIATE_WAVE_DATA
  xy[0] = InterpolateIntegratedWave(waves, 0, sample_fractional);
  waves += table_size_full;
  xy[1] = InterpolateIntegratedWave(waves, 0, sample_fractional);
#else
  xy[0] = InterpolateWave(waves, 0, sample_fractional);
  waves += table_size_full;
  xy[1] = InterpolateWave(waves, 0, sample_fractional);
#endif  // DIFFERENTIATE_WAVE_DATA
  return xy[0] + (xy[1] - xy[0]) * wt_fractional;
#endif
}

#if FM1_PLAITS_SINE_PAIRS
#define PLAITS_TERRAIN_SLOPES 1
#else
#define PLAITS_TERRAIN_SLOPES 0
#endif

// The surfaces and AUX compute their sine phases with 24 fractional bits
// folded into the constants. These powers of two leave every rounding as
// it was, and a phase rounded next to an offset of 1 or 4 has at most 24
// fractional bits. The conversion to an integer is therefore exact, and
// dropping the high bits wraps phases of either sign.
const float kCycle = 16777216.0f;
static_assert(kSineLUTBits == 9, "Terrain phase words use a 512-cell sine table");

inline __attribute__((always_inline)) float TerrainSine(
    float phase) {
  const uint32_t word = static_cast<int32_t>(phase);
  int index = (word >> 15) & 511;
#if PLAITS_TERRAIN_SLOPES
  __asm__("" : "+r"(index));
  const float term = fm1_sine_pairs[2 * index + 1] * static_cast<float>(word << 17);
#else
  const float term = (lut_sine[index + 1] - lut_sine[index]) *
      (static_cast<float>(word << 17) * (1.0f / 4294967296.0f));
#endif
  return lut_sine[index] + term;
}

// A trajectory that overshoots during a fast transition can push the two
// inner phases with products of coordinates below zero. The original
// lookup truncates toward zero and extrapolates there.
static __attribute__((noinline)) float NegativeTerrainSine(float phase) {
  const float cell = phase * (kSineLUTSize / kCycle);
  MAKE_INTEGRAL_FRACTIONAL(cell);
  const float* a = lut_sine + (cell_integral & 511);
  return a[0] + (a[1] - a[0]) * cell_fractional;
}

inline float TerrainProductSine(float phase) {
  return __builtin_expect(phase < 0.0f, 0)
      ? NegativeTerrainSine(phase) : TerrainSine(phase);
}

inline float Squash(float x, float a) {
  x *= a;
  return x / (1.0f + __builtin_fabsf(x));
}

namespace {

template<int terrain_index>
inline float Terrain(float x, float y, const int8_t* user_terrain) {
  // The Sine function only works for a positive argument.
  // Thus, all calls to Sine include a positive offset of the argument!
  const float k = 4.0f * kCycle;
  switch (terrain_index) {
    case 0:
      {
        return (Squash(TerrainSine(k + x * (1.273f * kCycle)), 2.0f) - \
            TerrainProductSine(
                k + y * (x + 1.571f) * (0.637f * kCycle))) * 0.57f;
      }
      break;
    case 1:
      {
        const float xy = x * y;
        return TerrainSine(
            k + TerrainSine(k + (x + y) * (0.637f * kCycle)) /
                (0.2f + xy * xy) * (0.159f * kCycle));
      }
      break;
    case 2:
      {
        const float xy = x * y;
        return TerrainSine(
            k + TerrainProductSine(k + (2.387f * kCycle) * xy) /
                (0.350f + xy * xy) * (0.159f * kCycle));
      }
      break;
    case 3:
      {
        // Preserve the rounded x*y before the relaxed compiler moves the scale.
#if PLAITS_TERRAIN_SLOPES
        float xy = x * y;
        __asm__("" : "+r"(xy));
#else
        const volatile float xy = x * y;
#endif
        const float xys = (x - 0.25f) * (y + 0.25f);
        return TerrainSine(
            k + xy / (2.0f + __builtin_fabsf(5.0f * xys)) * (6.366f * kCycle));
      }
      break;
    case 4:
      {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // The addition of the two quotients rounds before the phase offset.
        const float phase =
            0.159f / (0.170f + __builtin_fabsf(y - 0.25f)) +
            0.477f / (0.350f + __builtin_fabsf((x + 0.5f) * (y + 1.5f))) + 4.0f;
#if PLAITS_TERRAIN_SLOPES
        // The positive quotients keep phase in [4, 8), where a
        // single-precision mantissa has 21 bits per cycle.
        uint32_t word;
        __builtin_memcpy(&word, &phase, sizeof(word));
        int index = (word >> 12) & 511;
        __asm__("" : "+r"(index));
        const float term = fm1_sine_pairs[2 * index + 1] * static_cast<float>(word << 20);
        return lut_sine[index] + term;
#else
        return TerrainSine(phase * kCycle);
#endif
#else
        return Sine(
          0.159f / (0.170f + __builtin_fabsf(y - 0.25f)) + \
          0.477f / (0.350f + __builtin_fabsf((x + 0.5f) * (y + 1.5f))) + 4.0f);
#endif
      }
      break;
    case 5:
    case 6:
    case 7:
      {
        return TerrainLookupWT(x, y, (7 - terrain_index) * kBankSamples) *
            kTerrainScale;
      }
      break;
    case 8:
      {
        return TerrainLookup(x, y, user_terrain);
      }
    default:
      return 0.0f;
  }
}

// The place on the terrains, fixed for a run of samples.
struct Place {
  float x_offset;
  float x_scale;
  float z_fractional;
  int bank_offset;
  int lower;
};

PLAITS_COMPACT static float Surface(
    int index, float x, float y, const int8_t* user_terrain) {
  switch (index) {
    case 0: return Terrain<0>(x, y, user_terrain);
#if PLAITS_TERRAIN_SLOPES
    case 4: return Terrain<4>(x, y, user_terrain);
    case 5:
    case 6:
    case 7:
      return TerrainLookupWT(x, y, (7 - index) * kBankSamples) * kTerrainScale;
#endif
    case 8: return TerrainLookup(x, y, user_terrain);
    default: return 0.0f;
  }
}

// A single sample, for the places and positions outside the loops. Only the
// two end surfaces contribute beyond the eight neighboring pairs.
PLAITS_COMPACT static __attribute__((noinline)) void RenderSample(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    bool with_aux) {
  const float kScale = 0.5f;
  float out_s = 0.0f;
  float aux_s = 0.0f;
  for (int j = 0; j < 2; ++j) {
    const float x = path_x[j] * place.x_scale + place.x_offset;
    const float y = path_y[j];
    const float low = Surface(place.lower, x, y, user_terrain);
    const float high = Surface(place.lower + 1, x, y, user_terrain);
    const float z = low + (high - low) * place.z_fractional;
    out_s += z;
    aux_s += y + z;
  }
  *out = kScale * out_s;
  if (with_aux) {
    *aux = TerrainSine(kCycle + 0.5f * kScale * kCycle * aux_s);
  }
}

#if PLAITS_TERRAIN_SLOPES

// The constants of the surfaces. R3 issues a short load beside a
// floating-point operation, where an immediate takes a slot of its own.
// The loops address the table from its center.
struct SurfaceConstants {
  float surfaces[22];
  float columns;
  float rows;
  uint32_t limit[2];
  float scale;
  float mean_scale;
};
static const SurfaceConstants kSurface = {
  {
    4.0f * kCycle, 0.637f * kCycle, 0.159f * kCycle, 1.273f * kCycle,
    2.387f * kCycle, 6.366f * kCycle, 0.25f * kCycle, kCycle,
    1.0f, 2.0f, 4.0f, 5.0f, 0.5f, 0.25f, 1.5f, 1.571f,
    0.57f, 0.2f, 0.350f, 0.159f, 0.170f, 0.477f
  },
  64.0f, 31.5f,
  // The first offsets whose stencils end beyond the table, for two adjacent
  // banks and for a single one. Negative offsets compare above both.
  { 191 * 132 - 2 - kBankSamples, 191 * 132 - 2 },
  kTerrainScale, 0.5f * kTerrainScale
};
static_assert(sizeof(kSurface) == 112, "The loops use fixed byte offsets");

// The state of a loop, at fixed offsets from r7.
struct Cursor {
  float x_offset;
  float x_scale;
  float z_fractional;
  float* out;
  float* aux;
  int bank_offset;
  const int16_t* waves;
};

#define TERRAIN_LOOP(body, bank) \
  Cursor cursor = { \
    place.x_offset, place.x_scale, place.z_fractional, \
    out, with_aux ? aux : NULL, bank, wav_integrated_waves \
  }; \
  register const float* constants __asm__("r4") = \
      reinterpret_cast<const float*>(&kSurface) + 16; \
  register const float* y __asm__("r5") = path_y; \
  register const float* x __asm__("r6") = path_x; \
  register Cursor* state __asm__("r7") = &cursor; \
  register const float* table __asm__("r3") = fm1_sine_pairs; \
  register size_t count __asm__("r15") = size; \
  __asm__ volatile( \
      body \
      : "+r"(y), "+r"(x), "+r"(count), "+r"(table) \
      : "r"(constants), "r"(state) \
      : "r0", "r1", "r2", "r8", "r9", "r10", "r11", "r12", "r13", "r14", \
        "memory", "cc")

#endif  // PLAITS_TERRAIN_SLOPES

// Renders samples at one place between the surfaces lo and lo + 1, both
// evaluated inline (no calls, no struct returns, and the compiler can share
// x * y style terms between the two surfaces).
// with_aux = false leaves AUX (a sine of the path and terrain sum, which feeds
// nothing else) unwritten, for when the caller does not read it. It is a
// run-time argument: a second copy of each of the eight pair renderers would
// cost about 5 KB of flash.
//
// Returns how many samples are left. Only the R3 loops with wavetable
// surfaces return early, before a sample beyond the edge of the table.
template<int lo>
PLAITS_COMPACT __attribute__((noinline)) size_t RenderPair(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  const float kScale = 0.5f;
  const float x_offset = place.x_offset;
  const float x_scale = place.x_scale;
  const float z_fractional = place.z_fractional;
  const int bank = place.bank_offset;

  for (size_t i = 0; i < size; ++i) {
    const float x0 = path_x[2 * i] * x_scale + x_offset;
    const float x1 = path_x[2 * i + 1] * x_scale + x_offset;
    const float y0 = path_y[2 * i];
    const float y1 = path_y[2 * i + 1];

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    // Share the rounded path coordinates across both surfaces.
    __asm__("" : : "r"(x0), "r"(x1));
#endif
    float low0, low1, high0, high1;
    if (lo == 5) {
      // Pairs 5 and 6 differ only in their bank offset. Keep both
      // banks together so they share each position's coordinates.
      low0 = TerrainLookupWT(x0, y0, bank);
      high0 = TerrainLookupWT(x0, y0, bank - kBankSamples);
      low1 = TerrainLookupWT(x1, y1, bank);
      high1 = TerrainLookupWT(x1, y1, bank - kBankSamples);
    } else {
      low0 = Terrain<lo>(x0, y0, user_terrain);
      low1 = Terrain<lo>(x1, y1, user_terrain);
      high0 = Terrain<lo + 1>(x0, y0, user_terrain);
      high1 = Terrain<lo + 1>(x1, y1, user_terrain);
    }
    // Interpolate each oversample separately. Keep the two power-of-two
    // bank scales outside the blend to save four multiplies.
    float out_s = 0.0f;
    float aux_s = 0.0f;
    const float z0 = low0 + (high0 - low0) * z_fractional;
    out_s += z0;
    aux_s += y0 + (lo == 5 ? kTerrainScale * z0 : z0);
    const float z1 = low1 + (high1 - low1) * z_fractional;
    out_s += z1;
    aux_s += y1 + (lo == 5 ? kTerrainScale * z1 : z1);
    out[i] = (lo == 5 ? kScale * kTerrainScale : kScale) * out_s;
    if (with_aux) {
      aux[i] = TerrainSine(kCycle + 0.5f * kScale * kCycle * aux_s);
    }
  }
  return 0;
}

#if PLAITS_TERRAIN_SLOPES

// The four pairs of evaluated surfaces, with the operations of Terrain in the
// same order, scheduled for R3. Each loop pairs the constants and coordinates
// with arithmetic. AUX is the last third of the body, and is skipped as a whole.

template<>
__attribute__((noinline)) size_t RenderPair<0>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r8 = [r6++=4]\n"
      "r0 = [r7+4]\n"
      "r1 = [r6++=4]\n"
      "r8 = r8 * r0 (f) #\n"
      "r2 = [r7+0]\n"
      "r9 = r1 * r0 (f) #\n"
      "r0 = [r4+-4]\n"
      "r8 = r8 + r2 (f) #\n"
      "r1 = [r4+-52]\n"
      "r9 = r9 + r2 (f)\n"
      "r10 = r8 * r1 (f) #\n"
      "r2 = [r4+-64]\n"
      "r11 = r8 + r0 (f) #\n"
      "r0 = [r5+0]\n"
      "r10 = r2 + r10 (f) #\n"
      "r2 = [r4+-60]\n"
      "r11 = r0 * r11 (f)\n"
      "r0 = ftoi(r10) (trunc)\n"
      "r10 = r11 * r2 (f) #\n"
      "r2 = [r4+-64]\n"
      "r11 = uextra(r0, p:15, l:9)\n"
      "r0 = r0 << 17 #\n"
      "r1 = [r4+-60]\n"
      "r3 <= insert(r11, p:3, l:9) #\n"
      "r1 = [r5+0]\n"
      "r11 = utof(r0) #\n"
      "r0 = [r3+4]\n"
      "r10 = r2 + r10 (f) #\n"
      "r2 = [r4+-60]\n"
      "r0 = r0 * r11 (f)\n"
      "r11 = r8 + r1 (f)\n"
      "r8 = r8 * r1 (f) #\n"
      "r1 = [r3+0]\n"
      "r11 = r11 * r2 (f)\n"
      "r12 = r1 + r0 (f) #\n"
      "r0 = [r4+-28]\n"
      "r8 = r8 * r8 (f) #\n"
      "r1 = [r4+-64]\n"
      "r12 = r12 * r0 (f)\n"
      "r11 = r1 + r11 (f) #\n"
      "r2 = [r4+4]\n"
      "r13 = r12 & 0x7FFFFFFF #\n"
      "r0 = [r4+-32]\n"
      "r8 = r2 + r8 (f)\n"
      "r13 = r0 + r13 (f)\n"
      "r11 = ftoi(r11) (trunc)\n"
      "r12 = r12 / r13 (f)\n"
      "r13 = uextra(r11, p:15, l:9)\n"
      "r14 = ftoi(r10) (trunc)\n"
      "r0 = r11 << 17\n"
      "r11 = r14 << 17\n"
      "r14 = uextra(r14, p:15, l:9)\n"
      "r11 = utof(r11)\n"
      "ifs (r10 < 0) goto .Lbelow1%=\n"
      ".Lread1%=:\n"
      "r3 <= insert(r14, p:3, l:9)\n"
      "r10 = utof(r0) #\n"
      "r0 = [r3+4]\n"
      "r11 = r0 * r11 (f) #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r13, p:3, l:9) #\n"
      "r2 = [r4+-52]\n"
      "r11 = r0 + r11 (f) #\n"
      "r0 = [r3+4]\n"
      "r13 = r9 * r2 (f) #\n"
      "r2 = [r4+0]\n"
      "r11 = r12 - r11 (f)\n"
      "r0 = r0 * r10 (f)\n"
      "r10 = r11 * r2 (f) #\n"
      "r2 = [r3+0]\n"
      "r1 = r1 + r13 (f)\n"
      "r11 = r2 + r0 (f)\n"
      "r0 = ftoi(r1) (trunc) #\n"
      "r1 = [r4+-56]\n"
      "r8 = r11 / r8 (f)\n"
      "r11 = r0 << 17 #\n"
      "r2 = [r4+-64]\n"
      "r8 = r8 * r1 (f) #\n"
      "r1 = [r4+-4]\n"
      "r12 = uextra(r0, p:15, l:9) #\n"
      "r0 = [r5+4]\n"
      "r2 = r2 + r8 (f)\n"
      "r8 = r9 + r1 (f)\n"
      "r1 = ftoi(r2) (trunc)\n"
      "r11 = utof(r11)\n"
      "r2 = r0 * r8 (f)\n"
      "r8 = uextra(r1, p:15, l:9)\n"
      "r13 = r1 << 17 #\n"
      "r1 = [r4+-60]\n"
      "r3 <= insert(r8, p:3, l:9)\n"
      "r8 = utof(r13) #\n"
      "r0 = [r3+4]\n"
      "r13 = r2 * r1 (f) #\n"
      "r2 = [r4+-64]\n"
      "r8 = r0 * r8 (f) #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r12, p:3, l:9) #\n"
      "r1 = [r5+4]\n"
      "r12 = r2 + r13 (f) #\n"
      "r2 = [r3+4]\n"
      "r0 = r0 + r8 (f)\n"
      "r8 = r2 * r11 (f) #\n"
      "r2 = [r3+0]\n"
      "r11 = r0 - r10 (f) #\n"
      "r0 = [r7+8]\n"
      "r2 = r2 + r8 (f) #\n"
      "r1 = [r4+-28]\n"
      "r8 = r11 * r0 (f) #\n"
      "r0 = [r5+4]\n"
      "r11 = r2 * r1 (f) #\n"
      "r1 = [r4+-60]\n"
      "r2 = r9 + r0 (f) #\n"
      "r0 = [r4+-32]\n"
      "r8 = r10 + r8 (f) #\n"
      "r0 = [r5+4]\n"
      "r10 = r2 * r1 (f) #\n"
      "r1 = [r4+-64]\n"
      "r9 = r9 * r0 (f)\n"
      "r10 = r1 + r10 (f)\n"
      "r13 = r11 & 0x7FFFFFFF #\n"
      "r2 = [r4+-32]\n"
      "r9 = r9 * r9 (f) #\n"
      "r1 = [r4+4]\n"
      "r2 = r2 + r13 (f)\n"
      "r9 = r1 + r9 (f)\n"
      "r11 = r11 / r2 (f)\n"
      "r1 = ftoi(r12) (trunc)\n"
      "r10 = ftoi(r10) (trunc)\n"
      "r2 = r1 << 17\n"
      "r1 = uextra(r1, p:15, l:9)\n"
      "r13 = utof(r2)\n"
      "r14 = r10 << 17\n"
      "ifs (r12 < 0) goto .Lbelow2%=\n"
      ".Lread2%=:\n"
      "r3 <= insert(r1, p:3, l:9)\n"
      "r10 = uextra(r10, p:15, l:9) #\n"
      "r1 = [r3+4]\n"
      "r12 = utof(r14) #\n"
      "r2 = [r3+0]\n"
      "r3 <= insert(r10, p:3, l:9)\n"
      "r10 = r1 * r13 (f) #\n"
      "r1 = [r3+4]\n"
      "r10 = r2 + r10 (f) #\n"
      "r2 = [r3+0]\n"
      "r12 = r1 * r12 (f) #\n"
      "r1 = [r4+0]\n"
      "r2 = r2 + r12 (f)\n"
      "r9 = r2 / r9 (f) #\n"
      "r2 = [r4+-56]\n"
      "r10 = r11 - r10 (f) #\n"
      "r1 = [r4+-64]\n"
      "r9 = r9 * r2 (f)\n"
      "r9 = r1 + r9 (f)\n"
      "r1 = ftoi(r9) (trunc)\n"
      "r9 = uextra(r1, p:15, l:9)\n"
      "r1 = r1 << 17 #\n"
      "r2 = [r4+0]\n"
      "r3 <= insert(r9, p:3, l:9)\n"
      "r9 = utof(r1) #\n"
      "r1 = [r3+4]\n"
      "r10 = r10 * r2 (f) #\n"
      "r2 = [r3+0]\n"
      "r9 = r1 * r9 (f) #\n"
      "r1 = [r7+12]\n"
      "r9 = r2 + r9 (f)\n"
      "r11 = r1 + 4 #\n"
      "r2 = [r7+8]\n"
      "r9 = r9 - r10 (f)\n"
      "r2 = r9 * r2 (f)\n"
      "r9 = r10 + r2 (f)\n"
      "r10 = r8 + r9 (f) #\n"
      "r2 = [r4+-16]\n"
      "[r7+12] = r11\n"
      "r10 = r10 * r2 (f) #\n"
      "r2 = [r7+16]\n"
      "[r1+0] = r10\n"
      "if (r2 == 0) goto .Lskip%=\n"
      "r0 = r0 + r9 (f) #\n"
      "r1 = [r5+0]\n"
      "r8 = r1 + r8 (f)\n"
      "r0 = r8 + r0 (f) #\n"
      "r1 = [r4+-40]\n"
      "r8 = r0 * r1 (f) #\n"
      "r0 = [r4+-36]\n"
      "r1 = r2 + 4\n"
      "r0 = r0 + r8 (f)\n"
      "r0 = ftoi(r0) (trunc)\n"
      "r8 = uextra(r0, p:15, l:9)\n"
      "r3 <= insert(r8, p:3, l:9) #\n"
      "[r7+16] = r1\n"
      "r8 = r0 << 17 #\n"
      "r0 = [r3+4]\n"
      "r8 = utof(r8) #\n"
      "r1 = [r3+0]\n"
      "r0 = r0 * r8 (f)\n"
      "r0 = r1 + r0 (f)\n"
      "[r2+0] = r0\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n"
      "goto .Ldone%=\n"
      ".Lbelow1%=:\n"
      "r14 = 0x38000000\n"
      "r10 = r10 * r14 (f)\n"
      "r14 = ftoi(r10) (trunc)\n"
      "r11 = ftof(r10) (trunc)\n"
      "r10 = r10 - r11 (f)\n"
      "r11 = 0x4F800000\n"
      "r11 = r10 * r11 (f)\n"
      "r14 = uextra(r14, p:0, l:9)\n"
      "goto .Lread1%=\n"
      ".Lbelow2%=:\n"
      "r1 = 0x38000000\n"
      "r12 = r12 * r1 (f)\n"
      "r1 = ftoi(r12) (trunc)\n"
      "r13 = ftof(r12) (trunc)\n"
      "r12 = r12 - r13 (f)\n"
      "r13 = 0x4F800000\n"
      "r13 = r12 * r13 (f)\n"
      "r1 = uextra(r1, p:0, l:9)\n"
      "goto .Lread2%=\n"
      ".Ldone%=:\n", 0);
  return 0;
}

template<>
__attribute__((noinline)) size_t RenderPair<1>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r8 = [r6++=4]\n"
      "r0 = [r7+4]\n"
      "r1 = [r6++=4]\n"
      "r8 = r8 * r0 (f) #\n"
      "r2 = [r7+0]\n"
      "r0 = r1 * r0 (f) #\n"
      "r1 = [r5+0]\n"
      "r8 = r8 + r2 (f)\n"
      "r9 = r0 + r2 (f) #\n"
      "r0 = [r4+-60]\n"
      "r10 = r8 + r1 (f)\n"
      "r8 = r8 * r1 (f) #\n"
      "r2 = [r4+-64]\n"
      "r10 = r10 * r0 (f) #\n"
      "r1 = [r4+4]\n"
      "r11 = r8 * r8 (f)\n"
      "r0 = r2 + r10 (f)\n"
      "r10 = ftoi(r0) (trunc)\n"
      "r12 = r1 + r11 (f)\n"
      "r13 = uextra(r10, p:15, l:9)\n"
      "r0 = r10 << 17\n"
      "r3 <= insert(r13, p:3, l:9) #\n"
      "r2 = [r4+-48]\n"
      "r10 = utof(r0) #\n"
      "r0 = [r3+4]\n"
      "r8 = r8 * r2 (f) #\n"
      "r1 = [r4+-64]\n"
      "r10 = r0 * r10 (f) #\n"
      "r0 = [r3+0]\n"
      "r8 = r1 + r8 (f)\n"
      "r10 = r0 + r10 (f)\n"
      "r13 = ftoi(r8) (trunc) #\n"
      "r0 = [r4+-56]\n"
      "r10 = r10 / r12 (f)\n"
      "r12 = uextra(r13, p:15, l:9)\n"
      "r10 = r10 * r0 (f)\n"
      "r13 = r13 << 17\n"
      "r10 = r1 + r10 (f)\n"
      "r13 = utof(r13) #\n"
      "r1 = [r4+8]\n"
      "r10 = ftoi(r10) (trunc)\n"
      "ifs (r8 < 0) goto .Lbelow1%=\n"
      ".Lread1%=:\n"
      "r8 = uextra(r10, p:15, l:9)\n"
      "r10 = r10 << 17\n"
      "r3 <= insert(r8, p:3, l:9)\n"
      "r8 = r1 + r11 (f) #\n"
      "r0 = [r3+4]\n"
      "r10 = utof(r10) #\n"
      "r2 = [r3+0]\n"
      "r3 <= insert(r12, p:3, l:9)\n"
      "r10 = r0 * r10 (f) #\n"
      "r0 = [r3+4]\n"
      "r10 = r2 + r10 (f) #\n"
      "r2 = [r3+0]\n"
      "r11 = r0 * r13 (f) #\n"
      "r0 = [r5+4]\n"
      "r11 = r2 + r11 (f) #\n"
      "r2 = [r4+-60]\n"
      "r12 = r9 + r0 (f) #\n"
      "r0 = [r4+-56]\n"
      "r8 = r11 / r8 (f)\n"
      "r11 = r12 * r2 (f) #\n"
      "r2 = [r5+4]\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-64]\n"
      "r9 = r9 * r2 (f)\n"
      "r2 = r0 + r8 (f)\n"
      "r0 = r0 + r11 (f)\n"
      "r8 = ftoi(r2) (trunc)\n"
      "r11 = ftoi(r0) (trunc)\n"
      "r0 = uextra(r8, p:15, l:9)\n"
      "r8 = r8 << 17\n"
      "r3 <= insert(r0, p:3, l:9)\n"
      "r12 = r11 << 17\n"
      "r11 = uextra(r11, p:15, l:9)\n"
      "r12 = utof(r12)\n"
      "r8 = utof(r8) #\n"
      "r0 = [r3+4]\n"
      "r13 = r9 * r9 (f)\n"
      "r8 = r0 * r8 (f) #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r11, p:3, l:9)\n"
      "r8 = r0 + r8 (f) #\n"
      "r0 = [r3+4]\n"
      "r8 = r8 - r10 (f) #\n"
      "r2 = [r7+8]\n"
      "r11 = r0 * r12 (f) #\n"
      "r0 = [r3+0]\n"
      "r8 = r8 * r2 (f) #\n"
      "r1 = [r4+-48]\n"
      "r11 = r0 + r11 (f) #\n"
      "r0 = [r4+4]\n"
      "r8 = r10 + r8 (f)\n"
      "r9 = r9 * r1 (f) #\n"
      "r1 = [r4+-64]\n"
      "r10 = r0 + r13 (f)\n"
      "r9 = r1 + r9 (f) #\n"
      "r0 = [r4+-56]\n"
      "r10 = r11 / r10 (f)\n"
      "r1 = ftoi(r9) (trunc)\n"
      "r10 = r10 * r0 (f)\n"
      "r11 = r1 << 17 #\n"
      "r2 = [r4+-64]\n"
      "r12 = uextra(r1, p:15, l:9) #\n"
      "r1 = [r4+8]\n"
      "r10 = r2 + r10 (f)\n"
      "r11 = utof(r11)\n"
      "r10 = ftoi(r10) (trunc)\n"
      "ifs (r9 < 0) goto .Lbelow2%=\n"
      ".Lread2%=:\n"
      "r9 = uextra(r10, p:15, l:9)\n"
      "r10 = r10 << 17\n"
      "r3 <= insert(r9, p:3, l:9)\n"
      "r9 = r1 + r13 (f) #\n"
      "r1 = [r3+0]\n"
      "r10 = utof(r10) #\n"
      "r2 = [r3+4]\n"
      "r3 <= insert(r12, p:3, l:9)\n"
      "r10 = r2 * r10 (f) #\n"
      "r2 = [r3+4]\n"
      "r10 = r1 + r10 (f) #\n"
      "r1 = [r3+0]\n"
      "r11 = r2 * r11 (f) #\n"
      "r2 = [r7+12]\n"
      "r1 = r1 + r11 (f)\n"
      "r1 = r1 / r9 (f)\n"
      "r9 = r1 * r0 (f) #\n"
      "r0 = [r4+-64]\n"
      "r1 = r2 + 4\n"
      "r9 = r0 + r9 (f)\n"
      "r9 = ftoi(r9) (trunc)\n"
      "r11 = uextra(r9, p:15, l:9)\n"
      "r3 <= insert(r11, p:3, l:9) #\n"
      "[r7+12] = r1\n"
      "r9 = r9 << 17 #\n"
      "r0 = [r3+4]\n"
      "r9 = utof(r9) #\n"
      "r1 = [r3+0]\n"
      "r9 = r0 * r9 (f)\n"
      "r9 = r1 + r9 (f)\n"
      "r0 = r9 - r10 (f) #\n"
      "r1 = [r7+8]\n"
      "r9 = r0 * r1 (f)\n"
      "r0 = r10 + r9 (f)\n"
      "r9 = r8 + r0 (f) #\n"
      "r1 = [r4+-16]\n"
      "r9 = r9 * r1 (f) #\n"
      "r1 = [r7+16]\n"
      "[r2+0] = r9\n"
      "r2 = [r5+4]\n"
      "if (r1 == 0) goto .Lskip%=\n"
      "r9 = r2 + r0 (f) #\n"
      "r0 = [r5+0]\n"
      "r8 = r0 + r8 (f)\n"
      "r8 = r8 + r9 (f) #\n"
      "r0 = [r4+-40]\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-36]\n"
      "r2 = r1 + 4\n"
      "r0 = r0 + r8 (f)\n"
      "r0 = ftoi(r0) (trunc)\n"
      "r2 = uextra(r0, p:15, l:9) #\n"
      "[r7+16] = r2\n"
      "r3 <= insert(r2, p:3, l:9)\n"
      "r0 = r0 << 17 #\n"
      "r2 = [r3+4]\n"
      "r8 = utof(r0) #\n"
      "r0 = [r3+0]\n"
      "r2 = r2 * r8 (f)\n"
      "r0 = r0 + r2 (f)\n"
      "[r1+0] = r0\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n"
      "goto .Ldone%=\n"
      ".Lbelow1%=:\n"
      "r12 = 0x38000000\n"
      "r8 = r8 * r12 (f)\n"
      "r12 = ftoi(r8) (trunc)\n"
      "r13 = ftof(r8) (trunc)\n"
      "r8 = r8 - r13 (f)\n"
      "r13 = 0x4F800000\n"
      "r13 = r8 * r13 (f)\n"
      "r12 = uextra(r12, p:0, l:9)\n"
      "goto .Lread1%=\n"
      ".Lbelow2%=:\n"
      "r12 = 0x38000000\n"
      "r9 = r9 * r12 (f)\n"
      "r12 = ftoi(r9) (trunc)\n"
      "r11 = ftof(r9) (trunc)\n"
      "r9 = r9 - r11 (f)\n"
      "r11 = 0x4F800000\n"
      "r11 = r9 * r11 (f)\n"
      "r12 = uextra(r12, p:0, l:9)\n"
      "goto .Lread2%=\n"
      ".Ldone%=:\n", 0);
  return 0;
}

template<>
__attribute__((noinline)) size_t RenderPair<2>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r8 = [r6++=4]\n"
      "r0 = [r7+4]\n"
      "r1 = [r6++=4]\n"
      "r8 = r8 * r0 (f) #\n"
      "r2 = [r7+0]\n"
      "r9 = r1 * r0 (f) #\n"
      "r0 = [r5+0]\n"
      "r1 = r8 + r2 (f)\n"
      "r8 = r9 + r2 (f) #\n"
      "r2 = [r4+-48]\n"
      "r9 = r1 * r0 (f) #\n"
      "r0 = [r4+-12]\n"
      "r10 = r9 * r9 (f) #\n"
      "r2 = [r5+0]\n"
      "r11 = r1 - r0 (f) #\n"
      "r1 = [r4+8]\n"
      "r12 = r2 + r0 (f) #\n"
      "r2 = [r4+-48]\n"
      "r10 = r1 + r10 (f) #\n"
      "r1 = [r4+-20]\n"
      "r11 = r11 * r12 (f) #\n"
      "r0 = [r4+-64]\n"
      "r2 = r9 * r2 (f)\n"
      "r1 = r11 * r1 (f)\n"
      "r11 = r0 + r2 (f)\n"
      "r12 = r1 & 0x7FFFFFFF #\n"
      "r1 = [r4+-28]\n"
      "r2 = ftoi(r11) (trunc)\n"
      "r12 = r1 + r12 (f)\n"
      "r13 = r2 << 17 #\n"
      "r0 = [r4+-44]\n"
      "r9 = r9 / r12 (f)\n"
      "r12 = uextra(r2, p:15, l:9) #\n"
      "r2 = [r4+-64]\n"
      "r9 = r9 * r0 (f)\n"
      "r13 = utof(r13)\n"
      "r2 = r2 + r9 (f)\n"
      "ifs (r11 < 0) goto .Lbelow1%=\n"
      ".Lread1%=:\n"
      "r9 = ftoi(r2) (trunc)\n"
      "r3 <= insert(r12, p:3, l:9)\n"
      "r11 = r9 << 17 #\n"
      "r2 = [r5+4]\n"
      "r9 = uextra(r9, p:15, l:9)\n"
      "r12 = r8 * r2 (f) #\n"
      "r2 = [r4+-48]\n"
      "r11 = utof(r11) #\n"
      "r0 = [r3+4]\n"
      "r14 = r12 * r2 (f) #\n"
      "r2 = [r4+-64]\n"
      "r13 = r0 * r13 (f) #\n"
      "r0 = [r3+0]\n"
      "r2 = r2 + r14 (f)\n"
      "r13 = r0 + r13 (f)\n"
      "r14 = ftoi(r2) (trunc) #\n"
      "r0 = [r4+-56]\n"
      "r10 = r13 / r10 (f)\n"
      "r13 = r14 << 17\n"
      "r10 = r10 * r0 (f) #\n"
      "r0 = [r4+-64]\n"
      "r13 = utof(r13)\n"
      "r0 = r0 + r10 (f) #\n"
      "r1 = [r4+8]\n"
      "r1 = uextra(r14, p:15, l:9)\n"
      "r10 = ftoi(r0) (trunc)\n"
      "ifs (r2 < 0) goto .Lbelow2%=\n"
      ".Lread2%=:\n"
      "r0 = uextra(r10, p:15, l:9)\n"
      "r10 = r10 << 17\n"
      "r3 <= insert(r0, p:3, l:9)\n"
      "r10 = utof(r10) #\n"
      "r0 = [r3+4]\n"
      "r14 = r12 * r12 (f) #\n"
      "r2 = [r4+8]\n"
      "r10 = r0 * r10 (f) #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r9, p:3, l:9)\n"
      "r9 = r0 + r10 (f) #\n"
      "r0 = [r3+4]\n"
      "r10 = r2 + r14 (f) #\n"
      "r2 = [r5+4]\n"
      "r11 = r0 * r11 (f) #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r1, p:3, l:9) #\n"
      "r1 = [r4+-12]\n"
      "r11 = r0 + r11 (f) #\n"
      "r0 = [r3+4]\n"
      "r8 = r8 - r1 (f) #\n"
      "r1 = [r7+8]\n"
      "r11 = r11 - r9 (f)\n"
      "r13 = r0 * r13 (f) #\n"
      "r0 = [r3+0]\n"
      "r11 = r11 * r1 (f)\n"
      "r13 = r0 + r13 (f) #\n"
      "r0 = [r4+-12]\n"
      "r9 = r9 + r11 (f)\n"
      "r0 = r2 + r0 (f) #\n"
      "r1 = [r4+-56]\n"
      "r10 = r13 / r10 (f)\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-20]\n"
      "r10 = r10 * r1 (f) #\n"
      "r1 = [r4+-64]\n"
      "r8 = r8 * r0 (f)\n"
      "r0 = r1 + r10 (f) #\n"
      "r1 = [r4+-28]\n"
      "r8 = r8 & 0x7FFFFFFF\n"
      "r10 = ftoi(r0) (trunc)\n"
      "r0 = r1 + r8 (f)\n"
      "r1 = uextra(r10, p:15, l:9)\n"
      "r8 = r12 / r0 (f) #\n"
      "r0 = [r4+-44]\n"
      "r10 = r10 << 17\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-64]\n"
      "r3 <= insert(r1, p:3, l:9)\n"
      "r0 = r0 + r8 (f)\n"
      "r8 = utof(r10) #\n"
      "r1 = [r3+4]\n"
      "r10 = ftoi(r0) (trunc)\n"
      "r8 = r1 * r8 (f)\n"
      "r0 = uextra(r10, p:15, l:9) #\n"
      "r1 = [r3+0]\n"
      "r10 = r10 << 17\n"
      "r3 <= insert(r0, p:3, l:9)\n"
      "r10 = utof(r10) #\n"
      "r0 = [r3+4]\n"
      "r8 = r1 + r8 (f) #\n"
      "r1 = [r3+0]\n"
      "r10 = r0 * r10 (f) #\n"
      "r0 = [r7+12]\n"
      "r1 = r1 + r10 (f)\n"
      "r10 = r1 - r8 (f) #\n"
      "r1 = [r7+8]\n"
      "r11 = r0 + 4\n"
      "r1 = r10 * r1 (f)\n"
      "r8 = r8 + r1 (f)\n"
      "r10 = r9 + r8 (f) #\n"
      "r1 = [r4+-16]\n"
      "[r7+12] = r11\n"
      "r10 = r10 * r1 (f) #\n"
      "r1 = [r7+16]\n"
      "[r0+0] = r10\n"
      "if (r1 == 0) goto .Lskip%=\n"
      "r8 = r2 + r8 (f) #\n"
      "r0 = [r5+0]\n"
      "r9 = r0 + r9 (f)\n"
      "r0 = r1 + 4 #\n"
      "r2 = [r4+-40]\n"
      "r8 = r9 + r8 (f)\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r4+-36]\n"
      "r0 = r2 + r8 (f) #\n"
      "[r7+16] = r0\n"
      "r8 = ftoi(r0) (trunc)\n"
      "r0 = uextra(r8, p:15, l:9)\n"
      "r3 <= insert(r0, p:3, l:9)\n"
      "r8 = r8 << 17 #\n"
      "r0 = [r3+4]\n"
      "r8 = utof(r8) #\n"
      "r2 = [r3+0]\n"
      "r0 = r0 * r8 (f)\n"
      "r0 = r2 + r0 (f)\n"
      "[r1+0] = r0\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n"
      "goto .Ldone%=\n"
      ".Lbelow1%=:\n"
      "r12 = 0x38000000\n"
      "r11 = r11 * r12 (f)\n"
      "r12 = ftoi(r11) (trunc)\n"
      "r13 = ftof(r11) (trunc)\n"
      "r11 = r11 - r13 (f)\n"
      "r13 = 0x4F800000\n"
      "r13 = r11 * r13 (f)\n"
      "r12 = uextra(r12, p:0, l:9)\n"
      "goto .Lread1%=\n"
      ".Lbelow2%=:\n"
      "r1 = 0x38000000\n"
      "r2 = r2 * r1 (f)\n"
      "r1 = ftoi(r2) (trunc)\n"
      "r13 = ftof(r2) (trunc)\n"
      "r2 = r2 - r13 (f)\n"
      "r13 = 0x4F800000\n"
      "r13 = r2 * r13 (f)\n"
      "r1 = uextra(r1, p:0, l:9)\n"
      "goto .Lread2%=\n"
      ".Ldone%=:\n", 0);
  return 0;
}

template<>
__attribute__((noinline)) size_t RenderPair<3>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r0 = [r6++=4]\n"
      "r8 = [r7+4]\n"
      "r9 = [r6++=4]\n"
      "r0 = r0 * r8 (f) #\n"
      "r1 = [r7+0]\n"
      "r8 = r9 * r8 (f) #\n"
      "r2 = [r4+-12]\n"
      "r9 = r0 + r1 (f) #\n"
      "r0 = [r5+0]\n"
      "r8 = r8 + r1 (f)\n"
      "r10 = r9 - r2 (f)\n"
      "r1 = r0 + r2 (f)\n"
      "r11 = r0 - r2 (f) #\n"
      "r2 = [r4+-20]\n"
      "r10 = r10 * r1 (f) #\n"
      "r1 = [r4+16]\n"
      "r11 = r11 & 0x7FFFFFFF\n"
      "r10 = r10 * r2 (f) #\n"
      "r2 = [r4+12]\n"
      "r11 = r1 + r11 (f) #\n"
      "r1 = [r4+-28]\n"
      "r10 = r10 & 0x7FFFFFFF\n"
      "r11 = r2 / r11 (f) #\n"
      "r2 = [r4+-8]\n"
      "r12 = r9 * r0 (f) #\n"
      "r0 = [r4+-16]\n"
      "r1 = r1 + r10 (f)\n"
      "r9 = r9 + r0 (f) #\n"
      "r0 = [r5+0]\n"
      "r10 = r12 / r1 (f) #\n"
      "r1 = [r4+-44]\n"
      "r2 = r0 + r2 (f)\n"
      "r10 = r10 * r1 (f) #\n"
      "r1 = [r4+-64]\n"
      "r9 = r9 * r2 (f)\n"
      "r10 = r1 + r10 (f)\n"
      "r9 = r9 & 0x7FFFFFFF #\n"
      "r2 = [r4+8]\n"
      "r10 = ftoi(r10) (trunc)\n"
      "r9 = r2 + r9 (f) #\n"
      "r2 = [r4+20]\n"
      "r12 = r10 << 17\n"
      "r9 = r2 / r9 (f)\n"
      "r10 = uextra(r10, p:15, l:9) #\n"
      "r1 = [r4+-24]\n"
      "r9 = r11 + r9 (f)\n"
      "r3 <= insert(r10, p:3, l:9)\n"
      "r10 = utof(r12) #\n"
      "r0 = [r3+4]\n"
      "r9 = r9 + r1 (f)\n"
      "r10 = r0 * r10 (f) #\n"
      "r0 = [r4+-12]\n"
      "r11 = uextra(r9, p:12, l:9) #\n"
      "r1 = [r5+4]\n"
      "r2 = r9 << 20 #\n"
      "r0 = [r3+0]\n"
      "r3 <= insert(r11, p:3, l:9)\n"
      "r9 = utof(r2) #\n"
      "r2 = [r3+4]\n"
      "r10 = r0 + r10 (f) #\n"
      "r0 = [r4+-12]\n"
      "r9 = r2 * r9 (f) #\n"
      "r2 = [r3+0]\n"
      "r11 = r1 + r0 (f)\n"
      "r9 = r2 + r9 (f)\n"
      "r2 = r8 - r0 (f)\n"
      "r9 = r9 - r10 (f) #\n"
      "r1 = [r7+8]\n"
      "r2 = r2 * r11 (f) #\n"
      "r0 = [r4+-20]\n"
      "r1 = r9 * r1 (f)\n"
      "r9 = r2 * r0 (f)\n"
      "r10 = r10 + r1 (f) #\n"
      "r0 = [r5+4]\n"
      "r9 = r9 & 0x7FFFFFFF #\n"
      "r1 = [r4+-28]\n"
      "r2 = r8 * r0 (f) #\n"
      "r0 = [r4+-16]\n"
      "r9 = r1 + r9 (f) #\n"
      "r1 = [r4+-8]\n"
      "r8 = r8 + r0 (f) #\n"
      "r0 = [r5+4]\n"
      "r9 = r2 / r9 (f) #\n"
      "r2 = [r4+-44]\n"
      "r11 = r0 + r1 (f) #\n"
      "r1 = [r4+-64]\n"
      "r9 = r9 * r2 (f) #\n"
      "r2 = [r4+-12]\n"
      "r8 = r8 * r11 (f)\n"
      "r2 = r0 - r2 (f) #\n"
      "r1 = [r4+8]\n"
      "r8 = r8 & 0x7FFFFFFF\n"
      "r11 = r2 & 0x7FFFFFFF #\n"
      "r2 = [r4+-64]\n"
      "r8 = r1 + r8 (f) #\n"
      "r1 = [r4+20]\n"
      "r9 = r2 + r9 (f) #\n"
      "r2 = [r4+16]\n"
      "r8 = r1 / r8 (f)\n"
      "r9 = ftoi(r9) (trunc) #\n"
      "r1 = [r4+12]\n"
      "r11 = r2 + r11 (f)\n"
      "r2 = uextra(r9, p:15, l:9)\n"
      "r11 = r1 / r11 (f)\n"
      "r1 = r9 << 17\n"
      "r3 <= insert(r2, p:3, l:9) #\n"
      "r2 = [r4+-24]\n"
      "r8 = r11 + r8 (f)\n"
      "r9 = utof(r1) #\n"
      "r1 = [r3+4]\n"
      "r8 = r8 + r2 (f)\n"
      "r9 = r1 * r9 (f)\n"
      "r11 = uextra(r8, p:12, l:9)\n"
      "r8 = r8 << 20 #\n"
      "r1 = [r3+0]\n"
      "r3 <= insert(r11, p:3, l:9)\n"
      "r8 = utof(r8) #\n"
      "r2 = [r3+4]\n"
      "r9 = r1 + r9 (f) #\n"
      "r1 = [r3+0]\n"
      "r8 = r2 * r8 (f) #\n"
      "r2 = [r7+12]\n"
      "r8 = r1 + r8 (f)\n"
      "r11 = r2 + 4 #\n"
      "r1 = [r7+8]\n"
      "r8 = r8 - r9 (f)\n"
      "r8 = r8 * r1 (f)\n"
      "r8 = r9 + r8 (f)\n"
      "r9 = r10 + r8 (f) #\n"
      "r1 = [r4+-16]\n"
      "[r7+12] = r11\n"
      "r9 = r9 * r1 (f) #\n"
      "r1 = [r7+16]\n"
      "[r2+0] = r9\n"
      "if (r1 == 0) goto .Lskip%=\n"
      "r0 = r0 + r8 (f) #\n"
      "r2 = [r5+0]\n"
      "r8 = r2 + r10 (f)\n"
      "r0 = r8 + r0 (f) #\n"
      "r2 = [r4+-40]\n"
      "r8 = r0 * r2 (f) #\n"
      "r0 = [r4+-36]\n"
      "r2 = r1 + 4\n"
      "r0 = r0 + r8 (f)\n"
      "r0 = ftoi(r0) (trunc)\n"
      "r8 = uextra(r0, p:15, l:9)\n"
      "r3 <= insert(r8, p:3, l:9) #\n"
      "[r7+16] = r2\n"
      "r8 = r0 << 17 #\n"
      "r0 = [r3+4]\n"
      "r8 = utof(r8) #\n"
      "r2 = [r3+0]\n"
      "r0 = r0 * r8 (f)\n"
      "r0 = r2 + r0 (f)\n"
      "[r1+0] = r0\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n", 0);
  return 0;
}

// The pairs with wavetable surfaces. A stencil outside the table leaves the
// loop before it is read and before the sample changes any state.

template<>
__attribute__((noinline)) size_t RenderPair<4>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r8 = [r6++=4]\n"
      "r0 = [r7+4]\n"
      "r9 = [r6++=4]\n"
      "r1 = r8 * r0 (f) #\n"
      "r2 = [r7+0]\n"
      "r8 = r9 * r0 (f) #\n"
      "r0 = [r4+-32]\n"
      "r9 = r1 + r2 (f) #\n"
      "r1 = [r4+-12]\n"
      "r8 = r8 + r2 (f) #\n"
      "r2 = [r5+0]\n"
      "r10 = r9 + r0 (f) #\n"
      "r0 = [r4+-16]\n"
      "r11 = r2 - r1 (f)\n"
      "r9 = r9 + r0 (f) #\n"
      "r0 = [r4+28]\n"
      "r11 = r11 & 0x7FFFFFFF #\n"
      "r1 = [r4+16]\n"
      "r10 = r10 * r0 (f) #\n"
      "r0 = [r4+-8]\n"
      "r1 = r1 + r11 (f)\n"
      "r0 = r2 + r0 (f) #\n"
      "r2 = [r4+12]\n"
      "r9 = r9 * r0 (f) #\n"
      "r0 = [r4+24]\n"
      "r11 = r2 / r1 (f) #\n"
      "r1 = [r5+0]\n"
      "r9 = r9 & 0x7FFFFFFF #\n"
      "r0 = [r4+8]\n"
      "r1 = ftof(r10) (trunc)\n"
      "r9 = r0 + r9 (f) #\n"
      "r2 = [r4+20]\n"
      "r12 = r10 - r1 (f) #\n"
      "r1 = [r4+-32]\n"
      "r9 = r2 / r9 (f) #\n"
      "r2 = [r5+0]\n"
      "r10 = ftoi(r10) (trunc)\n"
      "r9 = r11 + r9 (f)\n"
      "r11 = r2 + r1 (f) #\n"
      "r2 = [r4+-24]\n"
      "r10 = r10 * 0x84 #\n"
      "r1 = [r4+24]\n"
      "r9 = r9 + r2 (f)\n"
      "r11 = r11 * r1 (f)\n"
      "r1 = uextra(r9, p:12, l:9)\n"
      "r0 = r9 << 20\n"
      "r9 = ftoi(r11) (trunc)\n"
      "r3 <= insert(r1, p:3, l:9) #\n"
      "r1 = [r7+20]\n"
      "r9 = r10 + r9\n"
      "r10 = utof(r0) #\n"
      "r0 = [r3+4]\n"
      "r9 = r9 + r1 #\n"
      "r1 = [r4+36]\n"
      "r10 = r0 * r10 (f)\n"
      "if (r9 >= r1) goto .Ledge%=\n"
      "r9 = r9 << 1 #\n"
      "r0 = [r7+24]\n"
      "r1 = ftof(r11) (trunc)\n"
      "r2 = r9 + r0 #\n"
      "r0 = [r3+0]\n"
      "r9 = r11 - r1 (f)\n"
      "r10 = r0 + r10 (f) #\n"
      "r0 = h[r2+0] (u)\n"
      "r11 = sextra(r0, p:0, l:16) #\n"
      "r0 = h[r2+2] (u)\n"
      "r1 = r2 + 264 #\n"
      "r2 = h[r2+4] (u)\n"
      "r0 = sextra(r0, p:0, l:16)\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+4] (u)\n"
      "r11 = r0 - r11\n"
      "r14 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+2] (u)\n"
      "r0 = r13 - r0 #\n"
      "r1 = h[r1+0] (u)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r13 = sextra(r1, p:0, l:16)\n"
      "r14 = r14 - r2\n"
      "r13 = r2 - r13 #\n"
      "r1 = [r4+-32]\n"
      "r0 = r0 - r11 #\n"
      "r2 = [r5+4]\n"
      "r14 = r14 - r13\n"
      "r0 = itof(r0)\n"
      "r14 = itof(r14) #\n"
      "r1 = [r4+28]\n"
      "r13 = itof(r13)\n"
      "r1 = r14 * r9 (f)\n"
      "r0 = r0 * r9 (f) #\n"
      "r2 = [r4+24]\n"
      "r9 = itof(r11)\n"
      "r11 = r13 + r1 (f) #\n"
      "r1 = [r4+-32]\n"
      "r9 = r9 + r0 (f) #\n"
      "r0 = [r4+28]\n"
      "r13 = r8 + r1 (f) #\n"
      "r1 = [r5+4]\n"
      "r11 = r11 - r9 (f) #\n"
      "r2 = [r4+-32]\n"
      "r13 = r13 * r0 (f) #\n"
      "r0 = [r4+24]\n"
      "r1 = r11 * r12 (f) #\n"
      "r2 = [r4+-12]\n"
      "r11 = ftof(r13) (trunc) #\n"
      "r0 = [r4+-32]\n"
      "r9 = r9 + r1 (f) #\n"
      "r1 = [r4+40]\n"
      "r11 = r13 - r11 (f)\n"
      "r9 = r9 * r1 (f) #\n"
      "r1 = [r4+-16]\n"
      "r12 = ftoi(r13) (trunc)\n"
      "r8 = r8 + r1 (f) #\n"
      "r1 = [r7+8]\n"
      "r9 = r9 - r10 (f) #\n"
      "r0 = [r4+-8]\n"
      "r12 = r12 * 0x84 #\n"
      "r2 = [r5+4]\n"
      "r9 = r9 * r1 (f)\n"
      "r0 = r2 + r0 (f) #\n"
      "r2 = [r4+-12]\n"
      "r9 = r10 + r9 (f) #\n"
      "r1 = [r5+4]\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-32]\n"
      "r10 = r1 - r2 (f) #\n"
      "r2 = [r4+8]\n"
      "r8 = r8 & 0x7FFFFFFF #\n"
      "r1 = [r4+16]\n"
      "r10 = r10 & 0x7FFFFFFF\n"
      "r8 = r2 + r8 (f) #\n"
      "r2 = [r5+4]\n"
      "r10 = r1 + r10 (f) #\n"
      "r1 = [r4+12]\n"
      "r13 = r2 + r0 (f) #\n"
      "r0 = [r4+20]\n"
      "r10 = r1 / r10 (f) #\n"
      "r1 = [r4+24]\n"
      "r8 = r0 / r8 (f)\n"
      "r13 = r13 * r1 (f) #\n"
      "r0 = [r4+-24]\n"
      "r1 = r10 + r8 (f)\n"
      "r8 = ftoi(r13) (trunc)\n"
      "r10 = r1 + r0 (f) #\n"
      "r0 = [r7+20]\n"
      "r1 = r12 + r8\n"
      "r8 = ftof(r13) (trunc)\n"
      "r12 = r1 + r0 #\n"
      "r0 = [r4+36]\n"
      "r8 = r13 - r8 (f) #\n"
      "r1 = [r7+24]\n"
      "r13 = r12 << 1\n"
      "if (r12 >= r0) goto .Ledge%=\n"
      "r0 = r13 + r1\n"
      "r12 = uextra(r10, p:12, l:9)\n"
      "r10 = r10 << 20\n"
      "r3 <= insert(r12, p:3, l:9) #\n"
      "r1 = h[r0+0] (u)\n"
      "r10 = utof(r10) #\n"
      "r2 = h[r0+2] (u)\n"
      "r12 = sextra(r1, p:0, l:16)\n"
      "r1 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r0+4] (u)\n"
      "r0 = r0 + 264\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r2 = [r3+4]\n"
      "r12 = r1 - r12\n"
      "r10 = r2 * r10 (f) #\n"
      "r2 = h[r0+2] (u)\n"
      "r13 = r13 - r1\n"
      "r14 = itof(r12)\n"
      "r12 = r13 - r12 #\n"
      "r1 = h[r0+0] (u)\n"
      "r0 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r0+4] (u)\n"
      "r13 = sextra(r1, p:0, l:16)\n"
      "r1 = sextra(r2, p:0, l:16)\n"
      "r2 = r0 - r13\n"
      "r0 = r1 - r0\n"
      "r13 = itof(r2)\n"
      "r0 = r0 - r2\n"
      "r12 = itof(r12)\n"
      "r0 = itof(r0)\n"
      "r12 = r12 * r8 (f)\n"
      "r0 = r0 * r8 (f) #\n"
      "r1 = [r7+12]\n"
      "r8 = r14 + r12 (f)\n"
      "r12 = r13 + r0 (f)\n"
      "r12 = r12 - r8 (f)\n"
      "r11 = r12 * r11 (f) #\n"
      "r0 = [r3+0]\n"
      "r8 = r8 + r11 (f) #\n"
      "r2 = [r4+40]\n"
      "r10 = r0 + r10 (f)\n"
      "r8 = r8 * r2 (f)\n"
      "r0 = r1 + 4 #\n"
      "r2 = [r7+8]\n"
      "r8 = r8 - r10 (f)\n"
      "r8 = r8 * r2 (f) #\n"
      "[r7+12] = r0\n"
      "r0 = r10 + r8 (f)\n"
      "r8 = r9 + r0 (f) #\n"
      "r2 = [r4+-16]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r7+16]\n"
      "[r1+0] = r8\n"
      "r8 = [r5+4]\n"
      "if (r2 == 0) goto .Lskip%=\n"
      "r8 = r8 + r0 (f) #\n"
      "r0 = [r5+0]\n"
      "r0 = r0 + r9 (f)\n"
      "r8 = r0 + r8 (f) #\n"
      "r0 = [r4+-40]\n"
      "r1 = r2 + 4\n"
      "r8 = r8 * r0 (f) #\n"
      "r0 = [r4+-36]\n"
      "r0 = r0 + r8 (f)\n"
      "r0 = ftoi(r0) (trunc)\n"
      "r1 = uextra(r0, p:15, l:9) #\n"
      "[r7+16] = r1\n"
      "r3 <= insert(r1, p:3, l:9)\n"
      "r0 = r0 << 17 #\n"
      "r1 = [r3+4]\n"
      "r8 = utof(r0) #\n"
      "r0 = [r3+0]\n"
      "r1 = r1 * r8 (f)\n"
      "r0 = r0 + r1 (f)\n"
      "[r2+0] = r0\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n"
      ".Ledge%=:\n", 2 * kBankSamples);
  return count;
}

template<>
__attribute__((noinline)) size_t RenderPair<5>(
    const Place& place,
    const float* path_x,
    const float* path_y,
    const int8_t* user_terrain,
    float* out,
    float* aux,
    size_t size,
    bool with_aux) {
  TERRAIN_LOOP(
      ".Lnext%=:\n"
      "r8 = [r6++=4]\n"
      "r9 = [r7+4]\n"
      "r10 = [r6++=4]\n"
      "r0 = r8 * r9 (f) #\n"
      "r1 = [r7+0]\n"
      "r8 = r10 * r9 (f) #\n"
      "r2 = [r4+-32]\n"
      "r9 = r0 + r1 (f) #\n"
      "r0 = [r5+0]\n"
      "r8 = r8 + r1 (f) #\n"
      "r1 = [r4+28]\n"
      "r9 = r9 + r2 (f)\n"
      "r10 = r0 + r2 (f) #\n"
      "r0 = [r4+24]\n"
      "r9 = r9 * r1 (f)\n"
      "r10 = r10 * r0 (f)\n"
      "r1 = ftoi(r9) (trunc)\n"
      "r0 = ftoi(r10) (trunc)\n"
      "r11 = r1 * 0x84\n"
      "r11 = r11 + r0 #\n"
      "r0 = [r7+20]\n"
      "r12 = ftof(r10) (trunc)\n"
      "r11 = r11 + r0 #\n"
      "r1 = [r4+32]\n"
      "r10 = r10 - r12 (f)\n"
      "r12 = r11 << 1 #\n"
      "r0 = [r7+24]\n"
      "if (r11 >= r1) goto .Ledge%=\n"
      "r1 = r12 + r0\n"
      "r11 = ftof(r9) (trunc)\n"
      "r0 = r1 + 264 #\n"
      "r2 = h[r1+2] (u)\n"
      "r9 = r9 - r11 (f)\n"
      "r11 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+0] (u)\n"
      "r12 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+4] (u)\n"
      "r12 = r11 - r12\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r0+2] (u)\n"
      "r14 = itof(r12)\n"
      "r11 = r13 - r11\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r0+0] (u)\n"
      "r11 = r11 - r12 #\n"
      "r0 = h[r0+4] (u)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r0 = sextra(r0, p:0, l:16)\n"
      "r12 = r13 - r2\n"
      "r13 = r0 - r13\n"
      "r0 = r1 + 0x4200\n"
      "r13 = r13 - r12\n"
      "r11 = itof(r11)\n"
      "r13 = itof(r13)\n"
      "r12 = itof(r12)\n"
      "r13 = r13 * r10 (f)\n"
      "r1 = r11 * r10 (f)\n"
      "r11 = r12 + r13 (f) #\n"
      "r2 = h[r0+2] (u)\n"
      "r12 = r14 + r1 (f)\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r1 = h[r0+4] (u)\n"
      "r11 = r11 - r12 (f) #\n"
      "r2 = h[r0+0] (u)\n"
      "r14 = sextra(r1, p:0, l:16)\n"
      "r1 = r11 * r9 (f)\n"
      "r0 = r0 + 264\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r11 = r12 + r1 (f)\n"
      "r12 = r13 - r2 #\n"
      "r1 = h[r0+2] (u)\n"
      "r13 = r14 - r13\n"
      "r14 = sextra(r1, p:0, l:16) #\n"
      "r1 = h[r0+0] (u)\n"
      "r0 = r13 - r12 #\n"
      "r2 = h[r0+4] (u)\n"
      "r1 = sextra(r1, p:0, l:16)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r13 = r14 - r1\n"
      "r14 = r2 - r14\n"
      "r12 = itof(r12)\n"
      "r0 = itof(r0) #\n"
      "r1 = [r4+-32]\n"
      "r2 = r14 - r13\n"
      "r0 = r0 * r10 (f)\n"
      "r14 = itof(r2) #\n"
      "r2 = [r4+28]\n"
      "r12 = r12 + r0 (f)\n"
      "r10 = r14 * r10 (f) #\n"
      "r0 = [r4+24]\n"
      "r13 = itof(r13)\n"
      "r8 = r8 + r1 (f)\n"
      "r0 = r13 + r10 (f) #\n"
      "r1 = [r5+4]\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r4+-32]\n"
      "r10 = r0 - r12 (f)\n"
      "r0 = ftoi(r8) (trunc) #\n"
      "r1 = [r4+24]\n"
      "r9 = r10 * r9 (f) #\n"
      "r2 = [r5+4]\n"
      "r10 = r0 * 0x84 #\n"
      "r0 = [r4+-32]\n"
      "r9 = r12 + r9 (f)\n"
      "r12 = r2 + r0 (f)\n"
      "r11 = r11 - r9 (f) #\n"
      "r0 = [r7+8]\n"
      "r12 = r12 * r1 (f)\n"
      "r11 = r11 * r0 (f)\n"
      "r1 = ftoi(r12) (trunc)\n"
      "r9 = r9 + r11 (f) #\n"
      "r2 = [r7+20]\n"
      "r10 = r10 + r1\n"
      "r1 = ftof(r8) (trunc)\n"
      "r10 = r10 + r2\n"
      "r8 = r8 - r1 (f) #\n"
      "r1 = [r7+24]\n"
      "r11 = r10 << 1 #\n"
      "r2 = [r4+32]\n"
      "r1 = r11 + r1\n"
      "if (r10 >= r2) goto .Ledge%=\n"
      "r10 = ftof(r12) (trunc) #\n"
      "r2 = h[r1+4] (u)\n"
      "r10 = r12 - r10 (f) #\n"
      "r0 = h[r1+2] (u)\n"
      "r11 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+0] (u)\n"
      "r12 = sextra(r0, p:0, l:16)\n"
      "r0 = r1 + 264\n"
      "r13 = sextra(r2, p:0, l:16)\n"
      "r11 = r11 - r12 #\n"
      "r2 = h[r0+2] (u)\n"
      "r12 = r12 - r13\n"
      "r13 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r0+4] (u)\n"
      "r11 = r11 - r12 #\n"
      "r0 = h[r0+0] (u)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r0 = sextra(r0, p:0, l:16)\n"
      "r2 = r2 - r13\n"
      "r13 = r13 - r0\n"
      "r0 = itof(r12)\n"
      "r12 = r2 - r13\n"
      "r2 = itof(r11)\n"
      "r11 = itof(r12)\n"
      "r2 = r2 * r10 (f)\n"
      "r11 = r11 * r10 (f)\n"
      "r12 = itof(r13)\n"
      "r13 = r0 + r2 (f)\n"
      "r0 = r12 + r11 (f)\n"
      "r1 = r1 + 0x4200\n"
      "r11 = r0 - r13 (f)\n"
      "r0 = r1 + 264 #\n"
      "r2 = h[r1+0] (u)\n"
      "r11 = r11 * r8 (f)\n"
      "r12 = sextra(r2, p:0, l:16) #\n"
      "r2 = h[r1+2] (u)\n"
      "r11 = r13 + r11 (f) #\n"
      "r1 = h[r1+4] (u)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r13 = sextra(r1, p:0, l:16)\n"
      "r12 = r2 - r12 #\n"
      "r1 = h[r0+4] (u)\n"
      "r13 = r13 - r2 #\n"
      "r2 = h[r0+2] (u)\n"
      "r0 = sextra(r1, p:0, l:16) #\n"
      "r1 = h[r0+0] (u)\n"
      "r2 = sextra(r2, p:0, l:16)\n"
      "r1 = sextra(r1, p:0, l:16)\n"
      "r0 = r0 - r2\n"
      "r14 = r2 - r1\n"
      "r1 = r13 - r12\n"
      "r0 = r0 - r14\n"
      "r1 = itof(r1)\n"
      "r0 = itof(r0)\n"
      "r1 = r1 * r10 (f)\n"
      "r10 = r0 * r10 (f)\n"
      "r0 = itof(r14)\n"
      "r2 = itof(r12)\n"
      "r0 = r0 + r10 (f)\n"
      "r1 = r2 + r1 (f)\n"
      "r0 = r0 - r1 (f) #\n"
      "r2 = [r7+12]\n"
      "r0 = r0 * r8 (f)\n"
      "r8 = r1 + r0 (f)\n"
      "r10 = r11 - r8 (f) #\n"
      "r0 = [r7+8]\n"
      "r1 = r2 + 4\n"
      "r10 = r10 * r0 (f) #\n"
      "r0 = [r7+16]\n"
      "r8 = r8 + r10 (f) #\n"
      "[r7+12] = r1\n"
      "r10 = r9 + r8 (f) #\n"
      "r1 = [r4+44]\n"
      "r10 = r10 * r1 (f)\n"
      "[r2+0] = r10\n"
      "r1 = [r4+40]\n"
      "if (r0 == 0) goto .Lskip%=\n"
      "r9 = r9 * r1 (f) #\n"
      "r2 = [r5+0]\n"
      "r8 = r8 * r1 (f) #\n"
      "r1 = [r5+4]\n"
      "r9 = r2 + r9 (f)\n"
      "r8 = r1 + r8 (f)\n"
      "r1 = r0 + 4 #\n"
      "r2 = [r4+-40]\n"
      "r8 = r9 + r8 (f)\n"
      "r8 = r8 * r2 (f) #\n"
      "r2 = [r4+-36]\n"
      "r8 = r2 + r8 (f) #\n"
      "[r7+16] = r1\n"
      "r8 = ftoi(r8) (trunc)\n"
      "r9 = uextra(r8, p:15, l:9)\n"
      "r3 <= insert(r9, p:3, l:9)\n"
      "r1 = r8 << 17 #\n"
      "r2 = [r3+4]\n"
      "r8 = utof(r1) #\n"
      "r1 = [r3+0]\n"
      "r8 = r2 * r8 (f)\n"
      "r1 = r1 + r8 (f)\n"
      "[r0+0] = r1\n"
      ".Lskip%=:\n"
      "r5 = r5 + 8\n"
      "if (--r15 != 0) goto .Lnext%=\n"
      ".Ledge%=:\n", place.bank_offset - kBankSamples);
  return count;
}

#undef TERRAIN_LOOP
#endif  // PLAITS_TERRAIN_SLOPES

}  // namespace

// A table instead of a switch, which would put its jump table in the code.
static size_t (* const kPairs[8])(
    const Place&, const float*, const float*, const int8_t*, float*, float*,
    size_t, bool) = {
  &RenderPair<0>, &RenderPair<1>, &RenderPair<2>, &RenderPair<3>,
  &RenderPair<4>, &RenderPair<5>, &RenderPair<5>, &RenderPair<7>
};

static inline bool Holds(float value, float increment) {
  float next = value + increment;
#if defined(__clang__)
  __asm__("" : "+r"(next));
#endif
  return next == value;
}

// The "magic circle" of FastSineOscillator::RenderQuadrature, two points per
// frame. A ramp whose first rounded step returns the stored value would repeat
// that value, so a held path leaves out both additions.
void WaveTerrainEngine::RenderPath(
    float frequency, float radius, float* path_x, float* path_y, size_t size) {
#if PLAITS_TERRAIN_SLOPES
  // The scaled frequency reaches exactly one at the cutoff.
  frequency = FiniteMin(frequency, 0.25f);
  radius *= 1.0f - frequency * 4.0f;
#else
  if (frequency >= 0.25f) {
    frequency = 0.25f;
    radius = 0.0f;
  } else {
    radius *= 1.0f - frequency * 4.0f;
  }
#endif
  float x = path_.x;
  float y = path_.y;
  const float norm = x * x + y * y;
  if (__builtin_expect(norm <= 0.5f || norm >= 2.0f, 0)) {
    const float scale = stmlib::fast_rsqrt_carmack(norm);
    x *= scale;
    y *= scale;
  }
  float epsilon = path_.epsilon;
  float amplitude = path_.radius;
  size *= 2;
  const float points = static_cast<float>(size);
  const float epsilon_step =
      (FastSineOscillator::Fast2Sin(frequency) - epsilon) / points;
  const float amplitude_step = (radius - amplitude) / points;

#if PLAITS_TERRAIN_SLOPES
  size_t single = size & 3;
#else
  size_t single = size;
#endif
  size -= single;
  while (single--) {
#if PLAITS_TERRAIN_SLOPES
#pragma clang fp reassociate(off) contract(off)
#endif
    epsilon += epsilon_step;
    x += epsilon * y;
    y -= epsilon * x;
    amplitude += amplitude_step;
    *path_x++ = amplitude * x;
    *path_y++ = amplitude * y;
  }
#if PLAITS_TERRAIN_SLOPES
  if (size) {
    register int moving __asm__("r0") =
        !Holds(epsilon, epsilon_step) || !Holds(amplitude, amplitude_step);
    register float* y_out __asm__("r6") = path_y;
    register float* x_out __asm__("r7") = path_x;
    register float x_state __asm__("r8") = x;
    register float y_state __asm__("r9") = y;
    register float e_state __asm__("r10") = epsilon;
    register float a_state __asm__("r11") = amplitude;
    register float e_step __asm__("r12") = epsilon_step;
    register float a_step __asm__("r13") = amplitude_step;
    register float* const end __asm__("r14") = path_x + size;
    // Four points per pass, each with the operations above in order.
    __asm__ volatile(
        "if (r0 == 0) goto .Lheld%=\n"
        ".Lramp%=:\n"
        "r10 = r10 + r12 (f)\n"
        "r0 = r10 * r9 (f)\n"
        "r11 = r11 + r13 (f)\n"
        "r8 = r8 + r0 (f)\n"
        "r0 = r10 * r8 (f)\n"
        "r10 = r10 + r12 (f)\n"
        "r9 = r9 - r0 (f)\n"
        "r0 = r10 * r9 (f)\n"
        "r1 = r11 * r8 (f)\n"
        "r8 = r8 + r0 (f)\n"
        "r0 = r10 * r8 (f)\n"
        "r2 = r11 * r9 (f)\n"
        "r9 = r9 - r0 (f)\n"
        "r11 = r11 + r13 (f)\n"
        "r10 = r10 + r12 (f)\n"
        "r0 = r10 * r9 (f)\n"
        "r3 = r11 * r8 (f)\n"
        "r8 = r8 + r0 (f)\n"
        "r0 = r10 * r8 (f)\n"
        "r4 = r11 * r9 (f)\n"
        "r11 = r11 + r13 (f)\n"
        "r5 = r11 * r8 (f)\n"
        "r9 = r9 - r0 (f)\n"
        "r0 = r11 * r9 (f)\n"
        "r10 = r10 + r12 (f)\n"
        "r2 = r10 * r9 (f) #\n"
        "[r6++=4] = r2\n"
        "r11 = r11 + r13 (f) #\n"
        "[r6++=4] = r4\n"
        "r8 = r8 + r2 (f) #\n"
        "[r7++=4] = r1\n"
        "r1 = r10 * r8 (f) #\n"
        "[r7++=4] = r3\n"
        "r0 = r11 * r8 (f) #\n"
        "[r6++=4] = r0\n"
        "r9 = r9 - r1 (f) #\n"
        "[r7++=4] = r5\n"
        "r0 = r11 * r9 (f) #\n"
        "[r7++=4] = r0\n"
        "[r6++=4] = r0\n"
        "if (r7 != r14) goto .Lramp%=\n"
        "goto .Lend%=\n"
        ".Lheld%=:\n"
        "r0 = r10 * r9 (f)\n"
        "r8 = r8 + r0 (f)\n"
        "r0 = r10 * r8 (f)\n"
        "r1 = r11 * r8 (f)\n"
        "r9 = r9 - r0 (f)\n"
        "r12 = r10 * r9 (f)\n"
        "r0 = r11 * r9 (f)\n"
        "r8 = r8 + r12 (f)\n"
        "r2 = r10 * r8 (f)\n"
        "r3 = r11 * r8 (f)\n"
        "r9 = r9 - r2 (f)\n"
        "r12 = r10 * r9 (f)\n"
        "r2 = r11 * r9 (f)\n"
        "r8 = r8 + r12 (f)\n"
        "r0 = r10 * r8 (f) #\n"
        "[r6++=4] = r0\n"
        "r1 = r11 * r8 (f) #\n"
        "[r7++=4] = r1\n"
        "r9 = r9 - r0 (f) #\n"
        "[r7++=4] = r3\n"
        "r0 = r10 * r9 (f) #\n"
        "[r6++=4] = r2\n"
        "r2 = r11 * r9 (f)\n"
        "r8 = r8 + r0 (f)\n"
        "r0 = r10 * r8 (f)\n"
        "r2 = r11 * r8 (f) #\n"
        "[r6++=4] = r2\n"
        "r9 = r9 - r0 (f) #\n"
        "[r7++=4] = r1\n"
        "r12 = r11 * r9 (f) #\n"
        "[r7++=4] = r2\n"
        "[r6++=4] = r12\n"
        "if (r7 != r14) goto .Lheld%=\n"
        ".Lend%=:\n"
        : "+r"(moving), "+r"(y_out), "+r"(x_out), "+r"(x_state), "+r"(y_state),
          "+r"(e_state), "+r"(a_state), "+r"(e_step)
        : "r"(a_step), "r"(end)
        : "r1", "r2", "r3", "r4", "r5", "memory", "cc");
    x = x_state;
    y = y_state;
    epsilon = e_state;
    amplitude = a_state;
  }
#endif
  path_.x = x;
  path_.y = y;
  path_.epsilon = epsilon;
  path_.radius = amplitude;
}

PLAITS_COMPACT void WaveTerrainEngine::Render(
    const EngineParameters& parameters,
    float* out,
    float* aux,
    size_t size,
    bool* already_enveloped) {
  const size_t kOversampling = 2;
  const float kScale = 1.0f / float(kOversampling);

  float* path_x = &temp_buffer_[0];
  float* path_y = &temp_buffer_[kOversampling * size];
  
  const float f0 = NoteToFrequency(parameters.note);
  const float attenuation = max(1.0f - 8.0f * f0, 0.0f);
  const float radius = 0.1f + 0.9f * parameters.timbre * attenuation * \
      (2.0f - attenuation);

  // Use the "magic sine" algorithm to generate sin and cos functions for the
  // trajectory coordinates.
  RenderPath(f0 * kScale, radius, path_x, path_y, size);
  
  const float offset_target = 1.9f * parameters.morph - 1.0f;
  int num_terrains = user_terrain_ ? 9 : 8;
  const float terrain_target =
      min(parameters.harmonics * 1.05f, 1.0f) * float(num_terrains - 1.0001f);
  const float frames = static_cast<float>(size);
  const float offset_increment = (offset_target - offset_) / frames;
  const float terrain_increment = (terrain_target - terrain_) / frames;
  // Both ramps hold when their first rounded steps return the stored values.
  // Moving ones change the place, and possibly the pair, on every sample.
  const size_t run = Holds(offset_, offset_increment) &&
      Holds(terrain_, terrain_increment) ? size : 1;

  const bool render_aux = !(parameters.skip & ENGINE_SKIP_AUX);
  for (size_t i = 0; i < size; i += run) {
    offset_ += offset_increment;
    terrain_ += terrain_increment;
    const float x_offset = offset_;
    const float z = terrain_;
    MAKE_INTEGRAL_FRACTIONAL(z);
    const float x_scale = 1.0f - __builtin_fabsf(x_offset);
    const Place place = {
      x_offset, x_scale, z_fractional, (7 - z_integral) * kBankSamples,
      z_integral
    };
    const float* const x = path_x + kOversampling * i;
    const float* const y = path_y + kOversampling * i;
    // The loops leave a sample beyond the table for the slower path.
    for (size_t n = 0; n < run; ++n) {
      if (static_cast<uint32_t>(z_integral) < 8) {
        n = run - kPairs[z_integral](
            place, x + kOversampling * n, y + kOversampling * n,
            user_terrain_, out + i + n, aux + i + n, run - n, render_aux);
        if (__builtin_expect(n == run, 1)) break;
      }
      RenderSample(
          place, x + kOversampling * n, y + kOversampling * n, user_terrain_,
          out + i + n, aux + i + n, render_aux);
    }
  }
}


#undef PLAITS_TERRAIN_SLOPES

}  // namespace plaits
