/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef PLAITS_DSP_DRUMS_KIT_RANDOM_H_
#define PLAITS_DSP_DRUMS_KIT_RANDOM_H_

#include "plaits_config.h"
#include "stmlib/utils/random.h"

namespace plaits {

inline uint32_t KitRandomWord(uint32_t* state) {
  *state = *state * 1664525L + 1013904223L;
  return *state;
}

template <bool local_state>
inline float KitRandomFloat(uint32_t* state);

template <>
inline float KitRandomFloat<true>(uint32_t* state) {
  return static_cast<float>(KitRandomWord(state)) / 4294967296.0f;
}

template <>
inline float KitRandomFloat<false>(uint32_t*) {
  return stmlib::Random::GetFloat();
}

#if defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM
// A value held in a register or on the stack is cheaper on R3 than an
// immediate rebuilt for every sample. This hides that it is a constant.
template <typename T>
__attribute__((always_inline)) inline void KeepValue(T& value) {
  __asm__("" : "+r"(value));
}
template <typename T, typename... Rest>
__attribute__((always_inline)) inline void KeepValue(T& value, Rest&... rest) {
  KeepValue(value);
  KeepValue(rest...);
}
#endif

}  // namespace plaits

#endif  // PLAITS_DSP_DRUMS_KIT_RANDOM_H_
