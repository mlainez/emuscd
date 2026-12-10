/* SPDX-License-Identifier: CC0-1.0 */
/*
 *  The SC-88's output stage: everything between the last firmware-exact
 *  sample and the connector.
 *
 *  libEmuSC models the digital machine. A real module then puts those
 *  samples through a converter and an analog board, and this file is the
 *  single place for that class of thing on the SC-88 - the same role
 *  analog_stage.cc plays for the devices that run through synth.cc. The
 *  SC-88's voice path is the xp_* C engine and never reaches synth.cc,
 *  so it needs its own.
 *
 *  Nothing here is [FW-EXACT]. Every section is [MEASURED], carries the
 *  measurement that produced it, and is meant to be deleted the day the
 *  mechanism it stands in for is modelled properly. Keeping such a term
 *  here rather than folded into a ROM-derived law is the whole point:
 *  one labelled place, easy to find and easy to remove.
 */
#ifndef EMUSC_XP_OUTPUT_H
#define EMUSC_XP_OUTPUT_H

#include "devices/sc88.h"

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

enum xp_output_section_type {
  XP_OUTPUT_LOW_SHELF,
  XP_OUTPUT_PEAKING,
  XP_OUTPUT_HIGH_SHELF
};

struct xp_output_section {
  enum xp_output_section_type type;
  float frequency;
  float gain_db;
  float q;
};

struct xp_output_biquad {
  float b0, b1, b2, a1, a2;
  float x1[2], x2[2], y1[2], y2[2];
};

/* The converter hold, as a symmetric FIR. 31 taps realises the target to
   0.003 dB through 13.9 kHz and 0.05 dB at 15 kHz at the chip's own
   32 kHz, 0.007 dB across the whole band at 44.1 kHz; only the last few
   hundred hertz before Nyquist fall short, where the target is a cusp.
   The cost is a constant group delay of XP_OUTPUT_HOLD_TAPS / 2
   samples on the whole render, 0.47 ms at 32 kHz. */

struct xp_output {
  struct xp_output_biquad section[XP_OUTPUT_MAX_SECTIONS];
  unsigned sections;
  /* The DAC's zero-order hold. See output.cc for the measurement. */
  float hold[XP_OUTPUT_HOLD_TAPS];
  /* The hold's history, as left/right frames in a ring every frame of
     which is stored twice, XP_OUTPUT_HOLD_TAPS apart: the newest frame is
     at hold_pos, which walks down, and the frame t back is at hold_pos + t
     with no wrap anywhere in the tap loop. */
  float hold_z[2 * XP_OUTPUT_HOLD_TAPS][2];
  unsigned hold_taps;
  unsigned hold_pos;
  /* The DC blocker, which lived inline in xp_device.c until it was
     moved here. It is not cited to any ROM either, so it belongs in the
     labelled stage rather than unmarked in the middle of the render. */
  float dc_pole;
  float dc_x[2], dc_y[2];
  bool enabled;
};

/* The profile itself, exposed so a test can assert its response. */
extern const struct xp_output_section XP_OUTPUT_RESPONSE[];
extern const unsigned XP_OUTPUT_RESPONSE_SECTIONS;

/* The analog board's own poles, as the R and C that make them. See
   output.cc for the schematic they are read from. */
struct xp_output_rc { double r_ohm, c_farad; };
extern const struct xp_output_rc
  XP_OUTPUT_ANALOG[XP_OUTPUT_ANALOG_SECTIONS];

#ifdef __cplusplus
}

namespace EmuSC { namespace Xp {

// Output stage (converter hold, analog board, DC blocker) for the
// XP-generation-1 engine (see engines/xp/README.md). The plain C types
// above are shared, unrenamed, with EmuSC::Xp::Device (device.h), which
// embeds struct xp_output by value, and with xp_output_test.c, which
// reads it directly.

/* Designs the profile at `rate` and clears the state. */
void output_init(struct xp_output *out, double rate);
void output_reset(struct xp_output *out);
void output_process(struct xp_output *out, float *stereo, size_t frames);

/* True when the stage is at rest and `stereo` is `frames` of zeros
   (common/rest.h): the block is then set to what output_process() would
   have made of it, +0 in every sample whatever the signs that came in,
   the hold's position is stepped past it, and output_process() must not
   be called for it. This is the stage that makes skipping the effects
   upstream safe: its result does not depend on the sign of a zero in its
   input or its state. False means nothing was done. */
bool output_idle(struct xp_output *out, float *stereo, size_t frames);

}}  // namespace EmuSC::Xp
#endif

#endif
