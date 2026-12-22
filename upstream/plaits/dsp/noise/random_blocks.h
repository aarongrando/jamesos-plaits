/* SPDX-License-Identifier: MIT
 *
 * Whole blocks of kBlockSize draws of Random::GetWord's sequence at once, for
 * generators that share the sequence and take their blocks in turn.
 */
#ifndef PLAITS_DSP_NOISE_RANDOM_BLOCKS_H_
#define PLAITS_DSP_NOISE_RANDOM_BLOCKS_H_

#include "plaits/dsp/dsp.h"

namespace plaits {

static_assert(kBlockSize == 12, "the multipliers are for blocks of 12 draws");

inline uint32_t SkipRandomBlock(uint32_t state) {
  return state * 2941245873u + 3167820124u;
}
inline uint32_t SkipThreeRandomBlocks(uint32_t state) {
  return state * 3963176977u + 2685635028u;
}

}  // namespace plaits

#endif  // PLAITS_DSP_NOISE_RANDOM_BLOCKS_H_
