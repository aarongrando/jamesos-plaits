/* SPDX-License-Identifier: MIT */
/* Device profile of the FM-1 and the SMK-37 Pro (JamesOS 1.0): the engine
 * switches both units are built with. Each default in the sources is 0, the
 * unmodified path; these are the paths measured on the units. A firmware
 * includes this file before any package header (JamesOS: firmware/product.h,
 * for its instrument build). Every entry can still be set from the command
 * line, which is how host tests build either side.
 *
 * Everything else the units are built with (44.1 kHz source rate, rate and
 * time calibration, amplitude cache, wave scratch placement) is the default
 * in the sources and needs no switch. */
#ifndef PLAITS_PROFILE_FM1_SMK37_H_
#define PLAITS_PROFILE_FM1_SMK37_H_

/* On the FM-1 only, trading 1542 bytes of RAM for flash lets both R3
 * toolchains keep the faster render loops. These tables are rebuilt with
 * the other wave data, before the audio core starts. */
#if !defined(FM1_PLAITS_EXPAND_PITCH_AND_SHAPE) && \
    defined(BR_PRODUCT_FM1) && BR_PRODUCT_FM1 && \
    defined(FM1_TOOLCHAIN_PI32V2_LLVM) && FM1_TOOLCHAIN_PI32V2_LLVM && \
    (!defined(FM1_PLAITS_PACK_WAVES) || FM1_PLAITS_PACK_WAVES)
#define FM1_PLAITS_EXPAND_PITCH_AND_SHAPE 1
#endif

#ifndef FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS
#define FM1_PLAITS_SIX_OP_SHARE_POSTPROCESS 1   /* six-operator FM: one post-process pass shared by the operators */
#endif
#ifndef FM1_PLAITS_VOICE_LEVEL_CACHE
#define FM1_PLAITS_VOICE_LEVEL_CACHE 1   /* voice: level law recomputed only when its inputs change */
#endif
#ifndef FM1_PLAITS_VOICE_DECAY_CACHE
#define FM1_PLAITS_VOICE_DECAY_CACHE 1   /* voice: decay law recomputed only when its inputs change */
#endif
#ifndef FM1_PLAITS_DIRECT_OUTPUT
#define FM1_PLAITS_DIRECT_OUTPUT 1   /* voice: raw frames gated, mixed and written straight to the caller */
#endif
#ifndef FM1_PLAITS_SQUARE_SUM_TABLE
#define FM1_PLAITS_SQUARE_SUM_TABLE 1   /* hi-hat: square-sum from a table */
#endif
#ifndef FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH
#define FM1_SIX_OP_FEEDBACK_ZERO_DISPATCH 1   /* six-operator FM: separate render when feedback is zero */
#endif
#ifndef FM1_SIX_OP_SCALING_REUSE
#define FM1_SIX_OP_SCALING_REUSE 1   /* six-operator FM: level scaling kept between blocks */
#endif
#if !defined(FM1_SIX_OP_PACK_BANKS) && ((defined(BR_PRODUCT_FM1) && BR_PRODUCT_FM1) || \
                                      (defined(BR_PRODUCT_SMK37) && BR_PRODUCT_SMK37))
#define FM1_SIX_OP_PACK_BANKS 1   /* both instruments expand indexed factory patches on first use */
#endif
#ifndef FM1_SIX_OP_SINE_SLOPE_TABLE
#define FM1_SIX_OP_SINE_SLOPE_TABLE 1   /* six-operator FM: sine with a slope table */
#endif

#ifndef FM1_PLAITS_SCALE_SINE_SLOPES
#define FM1_PLAITS_SCALE_SINE_SLOPES 1   /* FM: fold phase normalization into sine slopes */
#endif

#endif
