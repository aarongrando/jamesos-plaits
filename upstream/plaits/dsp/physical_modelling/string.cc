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
// Comb filter / KS string. "Lite" version of the implementation used in Rings.

#include "plaits/dsp/physical_modelling/string.h"

#include <cmath>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "plaits/dsp/dsp.h"
#include "plaits/dsp/noise/random_blocks.h"
#include "plaits/resources.h"

namespace plaits {
  
using namespace std;
using namespace stmlib;

PLAITS_COLD_INIT_ATTR void String::Init(float* line) {
  delay_ = 100.0f;
  Reset(line);
}

void String::Reset(float* line) {
  fill(line, line + kLineSize, 0.0f);
  string_write_ptr_ = stretch_write_ptr_ = 0;
  svf_state_1_ = svf_state_2_ = 0.0f;
  dc_x_ = 0.0f;
  dc_y_ = 0.0f;
  dispersion_noise_ = 0.0f;
  curved_bridge_ = 0.0f;
  src_phase_ = 0.0f;
  Refresh();
}

// Keep the same order as the per-voice computation. Small pitch and
// damping changes accumulate on every trip through the delay line.
void String::Parameters::Update(float amount, float b, float damping) {
  float cutoff = min(12.0f + damping * damping * 60.0f + b * 24.0f, 84.0f);
  non_linearity = amount;
  brightness = b;
  // Evaluate before the infinite-decay crossfade changes the cutoff.
  damping_ratio = SemitonesToRatio(cutoff);
  to_infinite = 0.0f;
  if (damping >= 0.95f) {
    to_infinite = 20.0f * (damping - 0.95f);
    b += to_infinite * (1.0f - b);
    cutoff += to_infinite * (128.0f - cutoff);
  }
  compensation = Interpolate(lut_svf_shift, cutoff, 1.0f);
  amount = __builtin_fabsf(amount);
  const float stretch = amount * (2.0f - amount);
  stretch_point = stretch * 0.225f;
  stretch_factor = 0.408f - stretch_point * 0.308f;
  noise_filter = 0.06f + 0.94f * b * b;
  const float noise = amount > 0.75f ? 4.0f * (amount - 0.75f) : 0.0f;
  noise_amount = noise * noise * 0.1f;
  bridge_curving = amount * amount * 0.01f;
  ap_gain = -0.618f * amount / (0.15f + amount);
}

namespace {

inline uint32_t FloatBits(float x) {
  uint32_t bits;
  __builtin_memcpy(&bits, &x, sizeof(bits));
  return bits;
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// Divides by the block size. A call has at most 48 samples.
static_assert(kStringRunSize == 48 && kBlockSize == 12, "check the division");
inline size_t Blocks(size_t size) { return size * 43 >> 9; }
#endif


inline float Hermite(const float* line, size_t t, float f)
    __attribute__((always_inline));

inline float Hermite(const float* line, size_t t, float f) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  const float xm1 = line[(t - 1) % kDelayLineSize];
  const float x0 = line[t % kDelayLineSize];
  const float x1 = line[(t + 1) % kDelayLineSize];
  const float x2 = line[(t + 2) % kDelayLineSize];
  const float c = (x1 - xm1) * 0.5f;
  const float v = x0 - x1;
  const float w = c + v;
  const float a = w + v + (x2 - x0) * 0.5f;
  return (((a * f) - (w + a)) * f + c) * f + x0;
}

inline void Fill(float* x, float value, size_t size) {
  for (; size >= 6; size -= 6) {
    x[0] = value;
    x[1] = value;
    x[2] = value;
    x[3] = value;
    x[4] = value;
    x[5] = value;
    x += 6;
  }
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  while (size--) *x++ = value;
}

// The noise is held in units of 2^-32, which saves scaling each draw. Its
// filter starts from zero or a value near the size of a draw.
const float kNoiseUnit = 4294967296.0f;

inline void StepNoise(uint32_t* state, float* noise, float coefficient)
    __attribute__((always_inline));

inline void StepNoise(uint32_t* state, float* noise, float coefficient) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  *state = *state * 1664525u + 1013904223u;
  const float draw = static_cast<float>(*state) - 0.5f * kNoiseUnit;
  *noise += coefficient * (draw - *noise);
}

}  // namespace

void String::Prepare(float f0, const Parameters& p, Run* run) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  float delay = 1.0f / f0;
  delay = FiniteClamp(delay, 4.0f, kDelayLineSize - 4.0f);

  // If there is not enough delay time in the delay line, we play at the
  // lowest possible note and we upsample on the fly with a shitty linear
  // interpolator. We don't care because it's a corner case (f0 < 11.7Hz)
  float src_ratio = delay * f0;
  if (src_ratio >= 0.9999f) {
    // When we are above 11.7 Hz, we make sure that the linear interpolator
    // does not get in the way.
    src_ratio = 1.0f;
  }
  run->src_ratio = src_ratio;

  float damping_f = FiniteMin(f0 * p.damping_ratio, 0.499f);
  damping_f += p.to_infinite * (0.4999f - damping_f);
  const float g = OnePole::tan<FREQUENCY_FAST>(damping_f);
  g_ = g;
  h_ = PositiveReciprocal(1.0f + 2.0f * g + g * g);
  run->target = delay * p.compensation;
  run->stretch_correction =
      FiniteClamp((160.0f / kSampleRate) * delay, 1.0f, 2.1f);
}

// One block of fixed taps, with either line wrapping.
uint32_t String::ReadWrappedTaps(float gain, const Run* run, float* x) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  const float* const line = run->line;
  float* const stretch_line = run->line + kDelayLineSize;
  const float fraction = main_fraction_;
  const float excitation = run->excitation;
  const bool held = run->held;
  size_t read = run->position + main_offset_;
  size_t write = stretch_write_ptr_;
  const size_t offset = ap_offset_;
  float last = line[(read + 1) % kDelayLineSize];
  uint32_t bits = 0;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  for (size_t i = 0; i < kBlockSize; ++i) {
    const float a = line[read-- % kDelayLineSize];
    const float feedback = stretch_line[(write + offset) % kStretchLineSize];
    float s = a + (last - a) * fraction;
    last = a;
    s += gain * feedback;
    stretch_line[write] = s;
    write = (write - 1) % kStretchLineSize;
    s = feedback - gain * s;
    s += held ? excitation : *x;
    *x++ = s;
    bits |= FloatBits(s);
  }
  stretch_write_ptr_ = static_cast<uint16_t>(write);
  return bits;
}

// Reads up to "size" taps, adds the excitation and moves the delay. Stops
// before a tap that needs a sample this run has not written yet.
size_t String::ReadTaps(const Parameters& p, Run* run, float* x, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  const float* const line = run->line;
  float* const stretch_line = run->line + kDelayLineSize;
  const float step = run->step;
  const bool dispersion = p.non_linearity > 0.0f;
  const bool noisy = dispersion && !run->noise_idle;
  const float correction = run->stretch_correction;
  const float stretch_point = p.stretch_point;
  const float stretch_factor = p.stretch_factor;
  const float ap_gain = p.ap_gain;
  const float noise_filter = p.noise_filter;
  const float noise_amount = p.noise_amount * (1.0f / kNoiseUnit);
  const float bridge_curving = p.bridge_curving;
  float delay = delay_;
  float curved_bridge = curved_bridge_;
  uint32_t bits = 0;
  size_t t = run->position;
  size_t i = 0;
  size_t write = stretch_write_ptr_;
  uint32_t rng = Random::state();
  float noise = dispersion_noise_ * kNoiseUnit;
  if (run->held) Fill(x, run->excitation, size);
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
  // A quiet filter was already advanced. With a coefficient and depth of
  // zero, the loop for noise gives the exact unmodulated taps. In the same
  // way, the loop for the bridge reads the taps that are too short to split.
  bool bridge = !dispersion;
  if (dispersion) {
    // The largest noise is half a unit. If the whole range of taps stays
    // on one side of the end of the line, and no allpass tap is short, the
    // loop needs no checks. Leave a sample on both sides for rounding.
    const float last = delay + step * static_cast<float>(
        static_cast<int>(size));
    const float swing = p.noise_amount * 0.501f;
    const float low = FiniteMin(delay, last) * (1.0f - swing);
    const float high = FiniteMax(delay, last) * (1.0f + swing);
    const float ratio = 1.0f - stretch_point * stretch_factor * correction;
    const size_t first = t - size + static_cast<size_t>(low * ratio);
    const size_t end = t + static_cast<size_t>(high * ratio) + 3;
    bridge = !noisy && high * stretch_point < 3.99f;
    if (low * stretch_point > 4.01f &&
        (end < kDelayLineSize ||
         static_cast<int>(first) > static_cast<int>(kDelayLineSize))) {
      const float* base = line + t -
          (end < kDelayLineSize ? 0 : kDelayLineSize);
      const struct {
        uint32_t multiplier, increment;
        float middle, step, coefficient, amount, one;
        float point, factor, correction, gain;
      } k = {
        1664525u, 1013904223u,
        0.5f * kNoiseUnit, step,
        noisy ? noise_filter : 0.0f, noise_amount, 1.0f,
        stretch_point, stretch_factor, correction, ap_gain,
      };
      float l0, l1, l2, l3, d;
      const float* tap;
      size_t n = size;
#define STRING_NOISE \
          "%[rng] *= %[l0] #\n%[l2] = [%[k]+8]\n" \
          "%[rng] = %[rng] + %[l1] #\n%[l3] = [%[k]+12]\n" \
          "%[l0] = utof(%[rng]) #\n%[l1] = [%[k]+16]\n" \
          "%[delay] = %[delay] + %[l3] (f) #\n%[l3] = [%[k]+20]\n" \
          "%[l0] = %[l0] - %[l2] (f) #\n%[l2] = [%[k]+24]\n" \
          "%[l0] = %[l0] - %[noise] (f)\n" \
          "%[l0] = %[l1] * %[l0] (f) #\n%[l1] = [%[k]+28]\n" \
          "%[noise] = %[noise] + %[l0] (f)\n" \
          "%[d] = %[noise] * %[l3] (f) #\n%[l3] = [%[k]+32]\n" \
          "%[d] = %[d] + %[l2] (f) #\n%[l2] = [%[k]+36]\n" \
          "%[d] = %[delay] * %[d] (f)\n" \
          "%[l0] = %[d] * %[l1] (f)\n" \
          "%[l1] = %[l0] * %[l3] (f)\n" \
          "%[l1] = %[l1] * %[l2] (f)\n" \
          "%[d] = %[d] - %[l1] (f)\n" \
          "%[l0] = ftou(%[l0]) (trunc)\n" \
          "%[p] = ftou(%[d]) (trunc)\n" \
          "%[l1] = ftof(%[d]) (trunc)\n" \
          "%[l0] = %[l0] + %[w]\n" \
          "%[p] = %[p] << 2\n" \
          "%[l0] = uextra(%[l0], p:0, l:8)\n" \
          "%[p] = %[base] + %[p]\n" \
          "%[l0] = %[l0] << 2\n" \
          "%[l0] = %[sbase] + %[l0]\n" \
          "%[d] = %[d] - %[l1] (f) #\n%[l2] = [%[p]+0]\n" \
          "%[base] = %[base] + -4 #\n%[l1] = [%[p]+4]\n" \
          "%[l1] = %[l1] - %[l2] (f) #\n%[l3] = [%[l0]+0]\n" \
          "%[l1] = %[l1] * %[d] (f) #\n%[p] = [%[k]+40]\n" \
          "%[l1] = %[l2] + %[l1] (f)\n" \
          "%[l0] = %[p] * %[l3] (f)\n" \
          "%[l1] = %[l1] + %[l0] (f) #\n%[l0] = [%[k]+0]\n" \
          "%[p] = %[p] * %[l1] (f) #\n%[l2] = [%[x]+0]\n" \
          "%[l3] = %[l3] - %[p] (f)\n" \
          "[%[sbase]+%[w]<<2] = %[l1]\n" \
          "%[w] = %[w] + -1\n" \
          "%[l3] = %[l3] + %[l2] (f) #\n%[l1] = [%[k]+4]\n" \
          "%[w] = uextra(%[w], p:0, l:8)\n" \
          "%[bits] = %[bits] | %[l3] #\n[%[x]++=4] = %[l3]\n"
      __asm__ volatile(
          "%[l0] = [%[k]+0]\n"
          "%[l1] = [%[k]+4]\n"
          "1:\n"
          STRING_NOISE
          "%[n] = %[n] + -1\n"
          "if (%[n] == 0) goto 2f\n"
          STRING_NOISE
          "if (--%[n] != 0) goto 1b\n"
          "2:\n"
          : [l0] "=&w"(l0), [l1] "=&w"(l1), [l2] "=&w"(l2), [l3] "=&w"(l3),
            [p] "=&w"(tap), [x] "+&w"(x), [d] "=&r"(d),
            [delay] "+&r"(delay), [noise] "+&r"(noise), [rng] "+&r"(rng),
            [w] "+&r"(write), [base] "+&r"(base), [bits] "+&r"(bits),
            [n] "+&r"(n)
          : [sbase] "w"(stretch_line), [k] "w"(&k)
          : "memory", "cc");
#undef STRING_NOISE
      i = size;
    }
  }
  if (bridge) {
    // Allow the taps older than this run on one side of the end of the
    // line, and stop at any other.
    size_t lowest = t + 2;
    size_t highest = kDelayLineSize - 3;
    const float* base = line + lowest;
    if (t + static_cast<size_t>(delay) > highest) {
      lowest = kDelayLineSize + 1;
      highest = t + kDelayLineSize - 64;
      base = line + 1;
    }
    const uint32_t span = highest - lowest;
    if (static_cast<int>(span) > 0) {
      const float k[] = {step, dispersion ? 0.0f : bridge_curving, 0.5f, 1.0f, 0.025f, -1.5f};
      float l1, l2, l3, l4, f, next;
      const float* tap;
      size_t relative = t - lowest;
      size_t n = size;
#define STRING_BRIDGE \
          "%[f] = %[l0] * %[l1] (f) #\n%[l3] = [%[k]+12]\n" \
          "%[next] = %[delay] + %[p] (f)\n" \
          "%[f] = %[l3] - %[f] (f)\n" \
          "%[f] = %[next] * %[f] (f)\n" \
          "%[p] = ftou(%[f]) (trunc)\n" \
          "%[l3] = ftof(%[f]) (trunc)\n" \
          "%[l1] = %[p] + %[t]\n" \
          "%[p] = %[l1] << 2\n" \
          "%[p] = %[base] + %[p]\n" \
          "if (%[l1] > %[span]) goto 2f\n" \
          "%[f] = %[f] - %[l3] (f) #\n%[l2] = [%[p]+4]\n" \
          "%[delay] = %[next] #\n%[l1] = [%[p]+0]\n" \
          "%[t] = %[t] + -1 #\n%[l0] = [%[p]+-4]\n" \
          "%[next] = %[l1] - %[l2] (f) #\n%[l3] = [%[p]+8]\n" \
          "%[l0] = %[l2] - %[l0] (f) #\n%[l4] = [%[k]+8]\n" \
          "%[l3] = %[l3] - %[l1] (f)\n" \
          "%[l0] = %[l0] * %[l4] (f)\n" \
          "%[l3] = %[l3] * %[l4] (f) #\n%[l4] = [%[k]+16]\n" \
          "%[p] = %[l0] + %[next] (f)\n" \
          "%[next] = %[p] + %[next] (f)\n" \
          "%[next] = %[next] + %[l3] (f) #\n%[l2] = [%[x]+0]\n" \
          "%[p] = %[p] + %[next] (f)\n" \
          "%[next] = %[next] * %[f] (f)\n" \
          "%[next] = %[next] - %[p] (f)\n" \
          "%[next] = %[f] * %[next] (f)\n" \
          "%[next] = %[l0] + %[next] (f)\n" \
          "%[next] = %[f] * %[next] (f)\n" \
          "%[next] = %[l1] + %[next] (f)\n" \
          "%[l0] = %[next] & 0x7fffffff #\n%[l1] = [%[k]+4]\n" \
          "%[l0] = %[l0] - %[l4] (f) #\n%[l4] = [%[k]+20]\n" \
          "%[l2] = %[next] + %[l2] (f)\n" \
          "%[p] = %[l0] & 0x7fffffff\n" \
          "%[l0] = %[p] + %[l0] (f) #\n%[p] = [%[k]+0]\n" \
          "ifs (%[next] < 0) {\n" \
          "%[l0] = %[l0] * %[l4] (f)\n" \
          "}\n" \
          "%[bits] = %[bits] | %[l2] #\n[%[x]++=4] = %[l2]\n"
      __asm__ volatile(
          "%[l1] = [%[k]+4]\n"
          "%[p] = [%[k]+0]\n"
          "1:\n"
          STRING_BRIDGE
          "%[n] = %[n] + -1\n"
          "if (%[n] == 0) goto 2f\n"
          STRING_BRIDGE
          "if (--%[n] != 0) goto 1b\n"
          "2:\n"
          : [l0] "+&w"(curved_bridge), [l1] "=&w"(l1), [l2] "=&w"(l2),
            [l3] "=&w"(l3), [l4] "=&w"(l4), [p] "=&w"(tap), [x] "+&w"(x),
            [f] "=&r"(f), [next] "=&r"(next), [delay] "+&r"(delay),
            [t] "+&r"(relative), [n] "+&r"(n), [bits] "+&r"(bits)
          : [base] "r"(base), [span] "r"(span), [k] "w"(k)
          : "memory", "cc");
#undef STRING_BRIDGE
      i = size - n;
    }
  }
  if (!i)
#endif
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  do {
    const float next = delay + step;
    float d = next;
    if (noisy) {
      StepNoise(&rng, &noise, noise_filter);
      d *= 1.0f + noise * noise_amount;
    } else if (!dispersion) {
      d *= 1.0f - curved_bridge * bridge_curving;
    }
    const float ap_delay = d * stretch_point;
    // The allpass tap is at most 0.225 of the delay. With the
    // correction capped at 2.1, the main tap exceeds 0.80 of the
    // delay, so a valid allpass tap implies a valid main tap.
    const bool stretched = dispersion && ap_delay >= 4.0f;
    if (stretched) d -= ap_delay * stretch_factor * correction;
    const size_t offset = static_cast<size_t>(d);
    const float fraction = d - static_cast<float>(offset);
    // The bridge can bend the delay into this run, or around the line.
    // Checks before the run rule that out for dispersion.
    if (__builtin_expect(offset - i - 2 > kDelayLineSize - 64 && i &&
                         !dispersion, 0)) {
      break;
    }
    delay = next;
    const size_t at = t + offset;
    float s;
    if (stretched) {
      const float a = line[at % kDelayLineSize];
      const float b = line[(at + 1) % kDelayLineSize];
      const float feedback = stretch_line[
          (write + static_cast<size_t>(ap_delay)) % kStretchLineSize];
      s = a + (b - a) * fraction;
      s += ap_gain * feedback;
      stretch_line[write] = s;
      write = (write - 1) % kStretchLineSize;
      s = feedback - s * ap_gain;
    } else {
      s = Hermite(line, at, fraction);
      if (!dispersion) {
        const float value = __builtin_fabsf(s) - 0.025f;
        const float sign = s > 0.0f ? 1.0f : -1.5f;
        curved_bridge = (__builtin_fabsf(value) + value) * sign;
      }
    }
    s += *x;
    *x++ = s;
    bits |= FloatBits(s);
    --t;
  } while (++i < size);
  if (noisy) {
    Random::Seed(rng);
    dispersion_noise_ = noise * (1.0f / kNoiseUnit);
  }
  stretch_write_ptr_ = static_cast<uint16_t>(write);
  if (!dispersion) curved_bridge_ = curved_bridge;
  delay_ = delay;
  run->bits = bits;
  return i;
}

// The rest of the loop: limiter, DC blocker and lowpass. Any position in the
// line, any level, and any interpolation phase.
void String::Filter(float* line, const float* x, float* out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  size_t write_ptr = string_write_ptr_;
  float previous = line[(write_ptr + 1) % kDelayLineSize];
  const float dc_pole = 1.0f - 20.0f / kSampleRate;
  const float g = g_, h = h_, phase = src_phase_;
  float s1 = svf_state_1_, s2 = svf_state_2_, dc_x = dc_x_, dc_y = dc_y_;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
  do {
    float s = *x++;
    if (__builtin_expect(__builtin_fabsf(s) > 20.0f, 0)) {
      s = __builtin_copysignf(20.0f, s);
    }
    dc_y = dc_y * dc_pole + s - dc_x;
    dc_x = s;
    const float band = g * ((dc_y - (s1 + s1) - g * s1 - s2) * h);
    const float mid = s1 + band;
    s1 = band + mid;
    const float low = g * mid;
    s = s2 + low;
    s2 = low + s;
    line[write_ptr] = s;
    write_ptr = StringLine::Previous(write_ptr);
    // Even at full rate, a + (b - a) rounds differently from b.
    *out++ += previous + (s - previous) * phase;
    previous = s;
  } while (--size);
  svf_state_1_ = s1;
  svf_state_2_ = s2;
  dc_x_ = dc_x;
  dc_y_ = dc_y;
  string_write_ptr_ = static_cast<uint16_t>(write_ptr);
}

// One step at a time: reduced rates, and delays close to either end of the
// line.
void String::ProcessSingle(
    const Parameters& p, Run* run, float* x, float* out, size_t size) {
  float* const line = run->line;
  const float src_ratio = run->src_ratio;
  // A freshly rotated pitch-history slot can be zero. No resonator step
  // occurs, and the interpolated output is constant.
  if (src_ratio == 0.0f) {
    const float held = Crossfade(line[(string_write_ptr_ + 2) % kDelayLineSize],
                                 line[(string_write_ptr_ + 1) % kDelayLineSize],
                                 src_phase_);
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    while (size--) *out++ += held;
    return;
  }
  for (; size; --size, ++x, ++out) {
    if (src_ratio != 1.0f) {
      float phase = src_phase_ + src_ratio;
      const bool step = phase > 1.0f;
      if (step) phase -= 1.0f;
      src_phase_ = phase;
      if (!step) {
        // Each step writes one output into the line before moving its cursor
        // back. The two newest entries are the history for interpolation.
        *out += Crossfade(line[(string_write_ptr_ + 2) % kDelayLineSize],
                          line[(string_write_ptr_ + 1) % kDelayLineSize],
                          phase);
        continue;
      }
    }
    run->position = string_write_ptr_;
    ReadTaps(p, run, x, 1);
    Filter(line, x, out, 1);
  }
}

void String::Process(
    float* const line, float f0, const Parameters& p, bool held,
    float excitation, float* x, float* out, size_t size) {
#if defined(__clang__)
#pragma clang fp reassociate(off)
#endif
  Run run;
  run.line = line;
  run.excitation = excitation;
  run.held = held;
  bool still = size >= still_from_;
  bool single = false;
  // Taps are read ahead of the filter. This gives the same samples as single
  // steps when every tap is older than the run.
  size_t longest = size;
  if (!still) {
    // The delay is interpolated over the whole call.
    const float delay = delay_;
    Prepare(f0, p, &run);
    const float target = run.target;
    run.step = (target - delay) / static_cast<float>(static_cast<int>(size));
    run.noise_idle = false;
    single = run.src_ratio != 1.0f;
    if (!single) src_phase_ = 1.0f;
    if (p.non_linearity > 0.0f) {
      run.noise_idle = p.noise_amount == 0.0f && !single &&
          size % kBlockSize == 0;
      // Noise moves the delay by up to 5% and the allpass shortens it by up
      // to 20%.
      const float nearest = FiniteMin(delay, target) * 0.75f;
      if (!(nearest > static_cast<float>(static_cast<int>(size + 2)))) {
        longest = kBlockSize;
        single |= !(nearest > kBlockSize + 2.0f);
      }
      single |= !(FiniteMax(delay, target) < 960.0f);
      float ap_delay = delay * p.stretch_point;
      if (run.noise_idle && !single && delay + run.step == delay &&
          ap_delay >= 4.0f) {
        // A rounded step of zero keeps every tap fixed. Longer calls take
        // smaller steps. Both offsets stay until the pitch or the shared
        // parameters change.
        still = true;
        still_from_ = static_cast<uint8_t>(size);
        const float main_delay = delay -
            ap_delay * p.stretch_factor * run.stretch_correction;
        main_offset_ = static_cast<uint16_t>(main_delay);
        main_fraction_ = main_delay -
            static_cast<float>(static_cast<size_t>(main_delay));
        ap_offset_ = static_cast<uint8_t>(ap_delay);
      }
    }
  } else {
    run.noise_idle = true;
    if (size > main_offset_) longest = kBlockSize;
  }

  if (run.noise_idle) {
    // A run of several blocks takes the draws that short calls would give
    // this string of three. The caller moves the generator on.
    // Zero depth still updates the filter. Even a quiet block from much
    // earlier can affect the delay tap when dispersion becomes audible.
    uint32_t block = Random::state();
    Random::Seed(SkipRandomBlock(block));
    const float coefficient = p.noise_filter;
    float noise = dispersion_noise_ * kNoiseUnit;
    size_t left = size;
    do {
      uint32_t state = block;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
      for (size_t n = 0; n < kBlockSize; ++n) {
        StepNoise(&state, &noise, coefficient);
      }
      block = SkipThreeRandomBlocks(block);
      left -= kBlockSize;
    } while (left);
    dispersion_noise_ = noise * (1.0f / kNoiseUnit);
  }

  if (__builtin_expect(single, 0)) {
    ProcessSingle(p, &run, x, out, size);
    return;
  }

  do {
    // Collect the exponents. A clear top bit rules out values above 2.
    size_t n = size < longest ? size : longest;
    size_t write_ptr = string_write_ptr_;
    if (still) {
      const float* const stretch_line = line + kDelayLineSize;
      float* wave = x;
      uint32_t bits = 0;
      size_t position = write_ptr;
      do {
        size_t m = kBlockSize;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
        const size_t read = (position + main_offset_) % kDelayLineSize;
        const size_t stretch_write = stretch_write_ptr_;
        const size_t ap_read =
            (stretch_write + ap_offset_) % kStretchLineSize;
        size_t room = read < ap_read ? read : ap_read;
        if (stretch_write < room) room = stretch_write;
        if (__builtin_expect(room >= kBlockSize - 1, 1)) {
          // Fixed offsets. Short allpass taps can feed back a value written
          // earlier in the run, so each write precedes the next tap read.
          size_t blocks = 1;
          if (room >= n - 1) {
            m = n;
            blocks = Blocks(n);
          }
          const float* main = line + read;
          const float* tap = stretch_line + ap_read;
          float* write = line + kDelayLineSize + stretch_write;
          float* to = wave;
          float last = line[(read + 1) % kDelayLineSize];
          float a, feedback, value, product;
#define STRING_TAP(i, l, x, store, load, add) \
              l " = " l " - " x " (f)" store \
              l " = " l " * %[frac] (f) #\n%[fb] = [%[tap]+-" #i "]\n" \
              l " = " x " + " l " (f)\n" \
              "%[p] = %[gain] * %[fb] (f)\n" \
              "%[v] = " l " + %[p] (f)" load \
              "%[p] = %[gain] * %[v] (f) #\n[%[write]+-" #i "] = %[v]\n" \
              add(i) \
              "%[bits] = %[bits] | %[v]\n"
#define STRING_HELD(i) \
              "%[v] = %[fb] - %[p] (f)\n" \
              "%[v] = %[v] + %[in] (f)\n"
#define STRING_BURST(i) \
              "%[v] = %[fb] - %[p] (f) #\n%[fb] = [%[wave]+" #i "]\n" \
              "%[v] = %[v] + %[fb] (f)\n"
#define STRING_LOAD(i, reg) " #\n" reg " = [%[main]+-" #i "]\n"
#define STRING_STORE(i) " #\n[%[wave]+" #i "] = %[v]\n"
#define STRING_TWO(prev, i, j, next, add) \
              STRING_TAP(i, "%[a]", "%[old]", STRING_STORE(prev), \
                         STRING_LOAD(j, "%[a]"), add) \
              STRING_TAP(j, "%[old]", "%[a]", STRING_STORE(i), \
                         STRING_LOAD(next, "%[old]"), add)
#define STRING_TAPS(add) \
              "%[a] = [%[main]+0]\n" \
          "1:\n" \
              STRING_TAP(0, "%[old]", "%[a]", "\n", STRING_LOAD(4, "%[old]"), add) \
              STRING_TWO(0, 4, 8, 12, add) STRING_TWO(8, 12, 16, 20, add) \
              STRING_TWO(16, 20, 24, 28, add) STRING_TWO(24, 28, 32, 36, add) \
              STRING_TWO(32, 36, 40, 44, add) \
              STRING_TAP(44, "%[a]", "%[old]", STRING_STORE(40), "\n", add) \
              "[%[wave]+44] = %[v]\n" \
          "%[blocks] = %[blocks] + -1\n" \
          "if (%[blocks] == 0) goto 2f\n" \
          "%[tap] = %[tap] + -48\n" \
          "%[write] = %[write] + -48\n" \
          "%[wave] = %[wave] + 48\n" \
          "%[main] = %[main] + -48 #\n%[a] = [%[main]+-48]\n" \
          "goto 1b\n" \
          "2:\n"
          if (__builtin_expect(held, 1)) {
            __asm__ volatile(STRING_TAPS(STRING_HELD)
                : [old] "+&w"(last), [a] "=&w"(a), [fb] "=&w"(feedback),
                  [v] "=&w"(value), [p] "=&r"(product), [bits] "+&r"(bits),
                  [main] "+&w"(main), [tap] "+&w"(tap), [write] "+&w"(write),
                  [wave] "+&w"(to), [blocks] "+&r"(blocks)
                : [frac] "r"(main_fraction_), [gain] "r"(p.ap_gain),
                  [in] "r"(excitation)
                : "memory");
          } else {
            __asm__ volatile(STRING_TAPS(STRING_BURST)
                : [old] "+&w"(last), [a] "=&w"(a), [fb] "=&w"(feedback),
                  [v] "=&w"(value), [p] "=&r"(product), [bits] "+&r"(bits),
                  [main] "+&w"(main), [tap] "+&w"(tap), [write] "+&w"(write),
                  [wave] "+&w"(to), [blocks] "+&r"(blocks)
                : [frac] "r"(main_fraction_), [gain] "r"(p.ap_gain)
                : "memory");
          }
#undef STRING_TAPS
#undef STRING_TWO
#undef STRING_STORE
#undef STRING_LOAD
#undef STRING_BURST
#undef STRING_HELD
#undef STRING_TAP
          stretch_write_ptr_ = static_cast<uint16_t>(
              stretch_write - m) % kStretchLineSize;
        } else
#endif
        {
          run.position = position;
          bits |= ReadWrappedTaps(p.ap_gain, &run, wave);
        }
        position -= m;
        wave += m;
        n -= m;
      } while (__builtin_expect(n != 0, 0));
      n = wave - x;
      run.bits = bits;
    } else {
      run.position = write_ptr;
      n = ReadTaps(p, &run, x, n);
    }
    size -= n;

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
    if (__builtin_expect(run.bits & 0x40000000, 0)) {
      for (size_t i = 0; i < n; ++i) {
        if (__builtin_fabsf(x[i]) > 20.0f) {
          x[i] = __builtin_copysignf(20.0f, x[i]);
        }
      }
    }
#endif
    do {
      size_t m = n < kBlockSize ? n : kBlockSize;
#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
      write_ptr = string_write_ptr_;
      size_t span = write_ptr + 1 < n ? write_ptr + 1 : n;
      size_t blocks = Blocks(span);
      float s1 = svf_state_1_, s2 = svf_state_2_;
      if (__builtin_expect(blocks != 0, 1)) {
        m = blocks * kBlockSize;
        // Keep both states at their original scale, even at subnormal levels.
        // Rotate the three registers holding the new input, previous input
        // and previous lowpass sample.
        float dc_x = dc_x_, dc_y = dc_y_;
        float previous = line[(write_ptr + 1) % kDelayLineSize];
        const float dc_pole = 1.0f - 20.0f / kSampleRate;
        const float* in = x;
        float* to = out;
        float* write = line + write_ptr;
        float next_x, a, b;
        static_assert(kBlockSize == 12, "Fixed R3 feedback span");
#define STRING_STEP(n, x, last, prev, load) \
        "%[y] = %[y] + " x " (f)\n" \
        "%[y] = %[y] - " last " (f)\n" \
        "%[a] = %[g] * %[s1] (f)\n" \
        "%[b] = %[s1] + %[s1] (f)\n" \
        "%[b] = %[y] - %[b] (f)\n" \
        "%[b] = %[b] - %[a] (f)\n" \
        "%[b] = %[b] - %[s2] (f)\n" \
        "%[b] = %[h] * %[b] (f)\n" \
        "%[b] = %[g] * %[b] (f)\n" \
        "%[a] = %[s1] + %[b] (f)\n" \
        "%[s1] = %[b] + %[a] (f)\n" \
        "%[a] = %[g] * %[a] (f)\n" \
        last " = %[s2] + %[a] (f)\n" \
        "%[s2] = %[a] + " last " (f) #\n[%[write]+-" #n "] = " last "\n" \
        "%[b] = " last " - " prev " (f) #\n%[a] = [%[out]+" #n "]\n" \
        "%[b] = " prev " + %[b] (f)\n" \
        "%[b] = %[a] + %[b] (f)" load
#define STRING_NEXT(n, next, reg) " #\n" reg " = [%[in]+" #next "]\n" \
        "%[y] = %[y] * %[pole] (f) #\n[%[out]+" #n "] = %[b]\n"
#define STRING_TRIPLE(i, j, k, load) \
        STRING_STEP(i, "%[next]", "%[x]", "%[prev]", \
                    STRING_NEXT(i, j, "%[prev]")) \
        STRING_STEP(j, "%[prev]", "%[next]", "%[x]", \
                    STRING_NEXT(j, k, "%[x]")) \
        STRING_STEP(k, "%[x]", "%[prev]", "%[next]", load)
        __asm__ volatile(
            "%[y] = %[y] * %[pole] (f) #\n%[next] = [%[in]+0]\n"
            "1:\n"
            STRING_TRIPLE(0, 4, 8, STRING_NEXT(8, 12, "%[next]"))
            STRING_TRIPLE(12, 16, 20, STRING_NEXT(20, 24, "%[next]"))
            STRING_TRIPLE(24, 28, 32, STRING_NEXT(32, 36, "%[next]"))
            STRING_TRIPLE(36, 40, 44, "\n")
            "%[in] = %[in] + 48 #\n[%[out]+44] = %[b]\n"
            "%[blocks] = %[blocks] + -1\n"
            "if (%[blocks] == 0) goto 2f\n"
            "%[out] = %[out] + 48\n"
            "%[write] = %[write] + -48\n"
            "%[y] = %[y] * %[pole] (f) #\n%[next] = [%[in]+0]\n"
            "goto 1b\n"
            "2:\n"
            : [x] "+&w"(dc_x), [next] "=&w"(next_x), [y] "+&r"(dc_y),
              [s1] "+&r"(s1), [s2] "+&r"(s2), [a] "=&w"(a), [b] "=&w"(b),
              [prev] "+&w"(previous), [in] "+&w"(in), [out] "+&w"(to),
              [write] "+&w"(write), [blocks] "+&r"(blocks)
            : [g] "r"(g_), [h] "r"(h_),
              [pole] "r"(dc_pole)
            : "memory", "cc");
#undef STRING_TRIPLE
#undef STRING_NEXT
#undef STRING_STEP
        svf_state_1_ = s1;
        svf_state_2_ = s2;
        dc_x_ = dc_x;
        dc_y_ = dc_y;
        string_write_ptr_ = static_cast<uint16_t>(
            (write_ptr - m) % kDelayLineSize);
      } else
#endif
      {
        Filter(line, x, out, m);
      }
      x += m;
      out += m;
      n -= m;
    } while (__builtin_expect(n != 0, 0));
  } while (__builtin_expect(size != 0, 0));
}

}  // namespace plaits
