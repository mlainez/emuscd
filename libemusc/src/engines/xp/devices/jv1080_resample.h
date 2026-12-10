/* SPDX-License-Identifier: CC0-1.0 */
/*
 *  The JV-1080 engine's own 32 kHz to host-rate converter.
 *
 *  The machine computes its audio at 32 kHz (scdb `01_hardware`: the wave
 *  ROM's own rate and 24.576 MHz / 768), and what its filters do near the
 *  top of the band is a property of that rate (`P-xxxx`, TASK-381). So the
 *  engine runs at 32 kHz whatever the host asks for, and this carries its
 *  output to the host rate: a streaming, stereo, Kaiser-windowed sinc
 *  interpolator. It is a clean converter and models nothing of the
 *  machine's own output stage - not its images above 16 kHz, not its
 *  analogue roll-off.
 *
 *  This is the JV-1080's alone. The Sound Canvas path's resampler
 *  (engines/gp/resampler.h) carries that device's measured output droop in
 *  its kernel, which is not this machine's.
 */

#ifndef EMUSC_XP_DEVICES_JV1080_RESAMPLE_H
#define EMUSC_XP_DEVICES_JV1080_RESAMPLE_H

#include <cstddef>

namespace EmuSC { namespace Xp {

class WorkerPool;

/* Taps each side of the kernel's centre, and the phase table's
   resolution. */
constexpr int kJvResampleHalf = 32;
constexpr int kJvResamplePhases = 256;
/* The most output frames one jv_resampler_pull renders, and the most input
   frames jv_resampler_plan asks for at once. */
constexpr int kJvResampleBlock = 512;

struct JvResampler {
  double ratio;          /* input samples per output sample */
  double position;       /* where the next output sits, in input samples */
  long long written;     /* input samples pushed, the primed zeros included */
  /* The input an output can still reach, oldest first, as interleaved
     stereo: history[0] and history[1] are push number `base`, and `held`
     frames follow it, so base + held is `written`. Kept as doubles, which
     hold every float exactly, because the kernel sums in double. */
  double *history;
  long long base;
  size_t held;
  /* One row of 2 * half pairs per phase: pair j of row p is tap j of the
     kernel at fraction p / phases and what the next phase's tap adds to
     it, tap j weighting the input j - half + 1 places after the sample at
     or before the output position. */
  double *table;
};

/* False on an allocation failure. inputRate and outputRate are in hertz. */
bool jv_resampler_init(struct JvResampler *rs, double inputRate,
                        double outputRate);
void jv_resampler_free(struct JvResampler *rs);
/* Back to its state at init: silence before input sample 0. */
void jv_resampler_reset(struct JvResampler *rs);
/* How many of the next `frames` outputs jv_resampler_pull can render once
   `*input` more input frames are pushed. Both are capped at
   kJvResampleBlock, and `*input` is the least those outputs need: the
   input is never run ahead of the output that asks for it. Zero with a
   nonzero `*input` means the next output alone needs more than a block;
   push that much and plan again. */
size_t jv_resampler_plan(const struct JvResampler *rs, size_t frames,
                          size_t *input);
/* `frames` of interleaved stereo input, at most kJvResampleBlock. */
void jv_resampler_push(struct JvResampler *rs, const float *stereo,
                        size_t frames);
/* Adds the next `frames` outputs into interleaved `stereo`: no more than
   jv_resampler_plan returned, with its input pushed. Each output depends
   only on the input held and its own position, so with a `pool` they are
   computed across its threads, and are the same bytes at every count. */
void jv_resampler_pull(struct JvResampler *rs, float *stereo, size_t frames,
                        WorkerPool *pool = nullptr);

}}  // namespace EmuSC::Xp

#endif
