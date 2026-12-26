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
  path_.Init();
  offset_ = 0.0f;
  terrain_ = 0.0f;
  temp_buffer_ = allocator->Allocate<float>(kMaxRunSize * 4);
  user_terrain_ = NULL;
}

PLAITS_COLD_INIT_ATTR void WaveTerrainEngine::Reset() {
  
}

static __attribute__((noinline)) float TerrainLookup(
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
static __attribute__((noinline)) float TerrainEdge(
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
  const float sample = (y + 1.0f) * 0.5f * float(table_size);
  const float wt = (x + 1.0f) * 0.5f * float(num_waves - 1);
  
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
  // The second row in the R3 mix subtracts the rounded first row before
  // adding its own interpolation term. Preserve that order.
  const int16_t* a = waves;
  // Address the six samples from one base register.

  const int16_t* b = a + table_size_full;
  const int d = int(a[1]) - a[0];
  const int dd = int(a[2]) - a[1] - d;
  const int db = int(b[2]) + b[0] - 2 * b[1];
  float low = float(d) + float(dd) * sample_fractional;
  float delta = float(b[1]) - (low + float(b[0]));
  __asm__("" : "+r"(delta));
  return low + (delta + float(db) * sample_fractional) * wt_fractional;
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

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    FM1_SIX_OP_SINE_SLOPE_TABLE && FM1_PLAITS_SCALE_SINE_SLOPES && \
    !FM1_SIX_OP_SINE_SLOPE_TEST
#define PLAITS_TERRAIN_SLOPES 1
#else
#define PLAITS_TERRAIN_SLOPES 0
#endif

// With positive phase and a power-of-two table size, scaling before
// wrapping preserves the fractional cell position exactly.
inline float TerrainSine(
    float phase, float* delta = nullptr, bool use_slopes = false) {
  const float cell = phase * kSineLUTSize;
  MAKE_INTEGRAL_FRACTIONAL(cell);
  const int index = cell_integral & ((1 << kSineLUTBits) - 1);
  const float a = lut_sine[index];
  float term;
#if PLAITS_TERRAIN_SLOPES
  if (use_slopes) {
    // Share surface 4's slope table base. Scaling the signed fraction
    // by a power of two also preserves extrapolation on overshoot.
    float scaled = cell_fractional * 4294967296.0f;
    __asm__("" : "+r"(scaled));
    term = fm1_sine_slopes[index] * scaled;
  } else
#endif
  {
    const float* second = lut_sine + 1;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    __asm__("" : "+r"(second));
#endif
    term = (second[index] - a) * cell_fractional;
  }
  if (delta) {
    *delta = term;
    return a;
  }
  return a + term;
}

// A fast jump between terrains can push the auxiliary phase below zero.
// Sine wraps positive arguments only. Reduce negative phases first so
// the table lookup stays within a single period on either side of zero.
static __attribute__((noinline)) float WrapNegative(float phase) {
  phase -= static_cast<float>(static_cast<int32_t>(phase));
  return phase < 0.0f ? phase + 1.0f : phase;
}

inline float TerrainAuxSine(float phase, bool use_slopes = false) {
  if (__builtin_expect(phase < 0.0f, 0)) phase = WrapNegative(phase);
  return TerrainSine(phase, nullptr, use_slopes);
}

// The outer sine on surfaces 1 and 2 has an offset of 4, with a
// displacement bounded by 0.159 / 0.2 times the inner sine. Even a
// one-cell extrapolation on the inner lookup keeps phase in [2, 8).
// Its binary32 fractional part therefore fits exactly in 22 bits.
inline float TerrainOuterSine(float* delta, float phase) {
#if PLAITS_TERRAIN_SLOPES
  const uint32_t word = static_cast<uint32_t>(phase * 4194304.0f);
  int index = (word >> 13) & 511;
  __asm__("" : "+r"(index));
  const float term = fm1_sine_slopes[index] * static_cast<float>(word << 19);
  if (delta) {
    *delta = term;
    return lut_sine[index];
  }
  return lut_sine[index] + term;
#else
  return TerrainSine(phase, delta);
#endif
}

inline float Squash(float x, float a) {
  x *= a;
  return x / (1.0f + __builtin_fabsf(x));
}

namespace {

template<int terrain_index>
inline float Terrain(float x, float y, const int8_t* user_terrain,
                     float* delta = nullptr) {
  // The Sine function only works for a positive argument.
  // Thus, all calls to Sine include a positive offset of the argument!
  const float k = 4.0f;
  switch (terrain_index) {
    case 0:
      {
        return (Squash(TerrainSine(k + x * 1.273f), 2.0f) - \
            TerrainSine(k + y * (x + 1.571f) * 0.637f)) * 0.57f;
      }
      break;
    case 1:
      {
        const float xy = x * y;
        return TerrainOuterSine(delta, k + TerrainSine(k + (x + y) * 0.637f) /
            (0.2f + xy * xy) * 0.159f);
      }
      break;
    case 2:
      {
        const float xy = x * y;
        return TerrainOuterSine(delta, k + TerrainSine(k + 2.387f * xy) /
            (0.350f + xy * xy) * 0.159f);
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
            k + xy / (2.0f + __builtin_fabsf(5.0f * xys)) * 6.366f, delta, true);
      }
      break;
    case 4:
      {
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        // R3 adds the positive offset to the first quotient before
        // adding the second. Keep both roundings when indexing the
        // wrapped cell directly, as in the other analytic surfaces.
        float phase;
        {
#pragma clang fp reassociate(off)
          phase = (k + 0.159f / (0.170f + __builtin_fabsf(y - 0.25f))) +
              0.477f / (0.350f + __builtin_fabsf((x + 0.5f) * (y + 1.5f)));
        }
#if PLAITS_TERRAIN_SLOPES
        // The positive quotients keep phase in [4, 8), where a
        // single-precision mantissa has 21 bits per cycle.
        uint32_t word;
        __builtin_memcpy(&word, &phase, sizeof(word));
        int index = (word >> 12) & 511;
        __asm__("" : "+r"(index));
        const float term = fm1_sine_slopes[index] * static_cast<float>(word << 20);
        if (delta) {
          *delta = term;
          return lut_sine[index];
        }
        return lut_sine[index] + term;
#else
        return TerrainSine(phase);
#endif
#else
        return Sine(
          0.159f / (0.170f + __builtin_fabsf(y - 0.25f)) + \
          0.477f / (0.350f + __builtin_fabsf((x + 0.5f) * (y + 1.5f))) + k);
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
};

// Renders samples at one place between the surfaces lo and lo + 1, both
// evaluated inline (no calls, no struct returns, and the compiler can share
// x * y style terms between the two surfaces).
// with_aux = false leaves AUX (a sine of the path and terrain sum, which feeds
// nothing else) unwritten, for when the caller does not read it. It is a
// run-time argument: a second copy of each of the eight pair renderers would
// cost about 5 KB of flash.
template<int lo>
__attribute__((noinline)) void RenderPair(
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
    // R3 mixes the upper surface's base and its interpolation term at
    // different points. Keep those roundings with the shorter lookups.
    constexpr bool separate = PLAITS_TERRAIN_SLOPES && lo >= 1 && lo <= 3;
    float term0, term1;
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
      high0 = Terrain<lo + 1>(x0, y0, user_terrain, separate ? &term0 : nullptr);
      high1 = Terrain<lo + 1>(x1, y1, user_terrain, separate ? &term1 : nullptr);
    }
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (separate) {
#pragma clang fp reassociate(off)
      const float low = low0 + low1;
      const float delta = lo == 1
          ? ((high0 + high1 - low) + term0) + term1
          : lo == 2 ? (((high0 - low) + term0) + high1) + term1
                    : ((((high0 - low0) + high1) + term0) - low1) + term1;
      const float sum = low + delta * z_fractional;
      out[i] = kScale * sum;
      if (with_aux) {
        aux[i] = TerrainAuxSine(1.0f + 0.25f * ((y0 + y1) + sum), lo == 3);
      }
      continue;
    }
    if (lo >= 4) {
#pragma clang fp reassociate(off)
      // The four wavetable lookups in pairs 5 and 6 have the same
      // power-of-two scale. Apply it once after the rounded blend.
      const float delta = (high0 - low0) + (high1 - low1);
      const float sum = ((low0 + low1) + delta * z_fractional) *
          (lo == 5 ? kTerrainScale : 1.0f);
      out[i] = kScale * sum;
      if (__builtin_expect(with_aux, 1)) {
        const float aux_s = (y0 + y1) + sum;
        aux[i] = TerrainAuxSine(1.0f + 0.5f * kScale * aux_s, lo == 4);
      }
      continue;
    }
#endif
    if (lo == 5) {
      low0 *= kTerrainScale;
      low1 *= kTerrainScale;
      high0 *= kTerrainScale;
      high1 *= kTerrainScale;
    }
    float out_s = 0.0f;
    float aux_s = 0.0f;
    const float z0 = low0 + (high0 - low0) * z_fractional;
    out_s += z0;
    aux_s += y0 + z0;
    const float z1 = low1 + (high1 - low1) * z_fractional;
    out_s += z1;
    aux_s += y1 + z1;
    out[i] = kScale * out_s;
    if (with_aux) {
      aux[i] = TerrainAuxSine(1.0f + 0.5f * kScale * aux_s);
    }
  }
}

}  // namespace

// A table instead of a switch, which would put its jump table in the code.
static void (* const kPairs[8])(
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

void WaveTerrainEngine::Render(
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
  path_.RenderQuadrature(
      f0 * kScale, radius, path_x, path_y, size * kOversampling);
  
  const float offset_target = 1.9f * parameters.morph - 1.0f;
  int num_terrains = user_terrain_ ? 9 : 8;
  const float terrain_target =
      min(parameters.harmonics * 1.05f, 1.0f) * float(num_terrains - 1.0001f);
  const float per_frame = 1.0f / static_cast<float>(size);
  const float offset_increment = (offset_target - offset_) * per_frame;
  const float terrain_increment = (terrain_target - terrain_) * per_frame;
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
    if (static_cast<uint32_t>(z_integral) < 8) {
      const Place place = {
        x_offset, x_scale, z_fractional, (7 - z_integral) * kBankSamples
      };
      kPairs[z_integral](
          place, path_x + kOversampling * i, path_y + kOversampling * i,
          user_terrain_, out + i, aux + i, run, render_aux);
      continue;
    }
    // The generic path (out-of-range pair), for a run as well.
    for (size_t n = 0; n < run; ++n) {
    const size_t ij = kOversampling * (i + n);
    const float x0 = path_x[ij] * x_scale + x_offset;
    const float x1 = path_x[ij + 1] * x_scale + x_offset;
    const float y0 = path_y[ij];
    const float y1 = path_y[ij + 1];

    // Only the two end surfaces can contribute outside the eight
    // neighboring pairs. Every further surface is silent.
    float lower[2] = {};
    float upper[2] = {};
    if (z_integral == 8) {
      lower[0] = Terrain<8>(x0, y0, user_terrain_);
      lower[1] = Terrain<8>(x1, y1, user_terrain_);
    } else if (z_integral == -1) {
      upper[0] = Terrain<0>(x0, y0, user_terrain_);
      upper[1] = Terrain<0>(x1, y1, user_terrain_);
    }
    const float ys[] = { y0, y1 };
    float out_s = 0.0f;
    float aux_s = 0.0f;
    for (size_t j = 0; j < kOversampling; ++j) {
      const float zz = lower[j] + (upper[j] - lower[j]) * z_fractional;
      out_s += zz;
      aux_s += ys[j] + zz;
    }
    out[i + n] = kScale * out_s;
    aux[i + n] = TerrainAuxSine(1.0f + 0.5f * kScale * aux_s);
    }
  }
}


#undef PLAITS_TERRAIN_SLOPES

}  // namespace plaits
