/* SPDX-License-Identifier: CC0-1.0 */
/*
 *  How an effect that sums its output into a mix finds out that it has
 *  nothing to add, so its caller can leave the block alone.
 *
 *  An effect is AT REST when every number it carries from one frame to the
 *  next - delay memory and filter state alike - is a zero. Fed a block of
 *  zeros it then stays at rest, because every product and sum it forms has
 *  only zeros for operands, and what it adds to the mix is a zero in every
 *  frame. Only its positions move: ring pointers and oscillator phases,
 *  which the effect steps on its own without touching a sample.
 *
 *  THE ONE THING SKIPPING CHANGES is the sign of a zero. Adding the
 *  effect's zero to a mix sample that is itself a zero can turn -0 into +0,
 *  and the effect's own stored zeros keep whatever signs they had. Addition,
 *  subtraction and multiplication carry such a difference forward only as
 *  the sign of another zero, never into a nonzero value, so a caller may
 *  skip exactly when whatever the mix passes through next ends in a stage
 *  that gives the same bits for either sign. The output hold (output.cc) is
 *  one: its sums start from +0, and a sum that starts from +0 is never -0.
 *
 *  The effects' coefficients are finite by construction - table words and
 *  clamped parameters - which is what makes a product with a zero a zero.
 */
#ifndef EMUSC_XP_COMMON_REST_H
#define EMUSC_XP_COMMON_REST_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* What an effect remembers between blocks about being at rest. */
struct xp_rest {
  /* Every state value was found to be a zero and no nonzero input has
     arrived since. */
  bool resting;
  /* Frames of zero input since the state was last looked at and found
     busy, or since anything nonzero went in. The state is looked at again
     only once this reaches the effect's memory length, so the looking
     costs about one comparison a frame however long a tail rings. */
  size_t quiet_frames;
};

#ifdef __cplusplus
}

namespace EmuSC { namespace Xp {

/* True when all `count` values are zeros, of either sign. A NaN is not. */
inline bool all_zero(const float *values, size_t count)
{
  for (size_t i = 0; i < count; ++i)
    if (values[i] != 0.0f)
      return false;
  return true;
}

/* A ring position `steps` further on, for a ring of `length`. */
inline size_t ring_forward(size_t position, size_t steps, size_t length)
{
  return (position + steps % length) % length;
}

/* The same, stepping down. */
inline size_t ring_back(size_t position, size_t steps, size_t length)
{
  return (position + length - steps % length) % length;
}

/* Whether an effect whose input for this block is `input` may sit the
   block out: the input is all zeros and so is its state. `stateIsZero` is
   asked for the state, and only when `memory` frames of zero input have
   gone by since it was last asked, so it may look at every value. A true
   return leaves it to the caller to step the effect's positions. */
template <class StateIsZero>
inline bool rest_through(struct xp_rest *rest, const float *input,
                         size_t frames, size_t memory,
                         StateIsZero stateIsZero)
{
  if (!all_zero(input, frames)) {
    rest->resting = false;
    rest->quiet_frames = 0;
    return false;
  }
  if (rest->resting)
    return true;
  if (rest->quiet_frames >= memory) {
    if (stateIsZero()) {
      rest->resting = true;
      return true;
    }
    rest->quiet_frames = 0;
  }
  rest->quiet_frames += frames < memory ? frames : memory;
  return false;
}

}}  // namespace EmuSC::Xp
#endif

#endif
