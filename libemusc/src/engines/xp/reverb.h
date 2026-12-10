/* SPDX-License-Identifier: CC0-1.0 */
#ifndef EMUSC_XP_REVERB_H
#define EMUSC_XP_REVERB_H

#include "rom.h"
#include "common/rest.h"
#include "devices/sc88.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* One reverb character as the ROM describes it: the graph above with this
 * character's own addresses, allpass enables and damping.
 *
 * `head` and `far` are ERAM addresses relative to the character's own base,
 * so buffer i runs from head[i] to far[i] inclusive and delivers its input
 * `far[i] - head[i]` samples later. `tap` are eight more addresses, which
 * land inside the buffers. `allpass[i]` is set where the character enables
 * that section's (-0.5, +0.5) coefficient pair; a disabled section still
 * has its buffer and runs as a plain delay. */
struct xp_reverb_character {
  uint16_t head[XP_REVERB_BUFFERS];
  uint16_t far[XP_REVERB_BUFFERS];
  uint16_t tap[XP_REVERB_TAPS];
  bool allpass[XP_REVERB_BUFFERS];
  uint8_t allpasses;                      /* how many pairs are enabled */
  uint16_t extent;                        /* the whole memory it spans */
  /* The per-half damping one-pole, from the character record's words
     16..19. Those four words are the coefficients at CRAM (59, 58) and
     (74, 75), one pair immediately before each tank half's reads, so each
     half has its own filter: on Room 1 and Plate the two differ, on Room 3,
     Hall 1 and Hall 2 they are equal. Each pair is one positive word and
     one negative word and the fields hold them in that order, so the filter
     is `y = -damp_pole*x + damp_input*y'`: the POSITIVE word is the pole
     and the negative one multiplies the input (`P-0360`). */
  float damp_input[2], damp_pole[2];
  /* The record's own input one-pole, where the record carries one:
     `y = input_in*x + input_pole*y'`. The two words sum to unity, so the
     filter passes DC untouched and only shapes the top - 0.38196 + 0.61792
     and 0.45093 + 0.54895 on the JV-1080's two filtered characters, and
     0.99988 + 0, an exact bypass, on its other five. A record that carries
     no such pair leaves both at zero and the device's pre-LPF PARAMETER
     drives the input filter instead, which is how the SC-88 reaches the
     same quantity. */
  float input_in, input_pole;
  /* The record's 53rd word, word 52, which the loader writes to an XP
     control register rather than to coefficient or program memory: the
     character's own return trim. `load_effect_character` (0x1216b) ends
     with one final direct write to `final_destination` of the layout's
     destination map - 0x3376, 0x336a and 0x3378 for layouts 0, 2 and 4 -
     which in every layout is the register two bytes below that layout's
     reverb Level (0x3378, 0x336c, 0x337a). `update_reverb_character`
     (0x121a6) clears exactly that pair, the two-word list at 0x1655e, to
     mute the module before reprogramming, and `update_effect_block_a`
     (0x12057) then restores the block with Level written LAST. So the two
     are one return path: Level carries the parameter, this word carries
     the character.
     Room 1, Room 2, Room 3, Hall 2 and Plate carry 32; Hall 1, Delay and
     Panning Delay carry 64; the two transition records carry 0, which is
     what holds the module silent across a program swap. The register's
     full scale is 512 = unity (`M-175`), so Hall 1 returns exactly twice
     what the other five reverb characters return. */
  uint16_t return_trim;
};

struct xp_reverb {
  struct xp_reverb_character character;
  /* One shared delay memory, addressed the way the chip addresses it: a
     base pointer that steps back one sample per sample, so a read at
     address R of something written at address W comes back R - W samples
     later whatever buffer the two belong to. Tap addresses then need no
     assignment to a buffer - they are just reads. */
  float *eram;
  unsigned eram_len, eram_pos;
  unsigned head[XP_REVERB_BUFFERS], far[XP_REVERB_BUFFERS];
  unsigned tap[XP_REVERB_TAPS];
  float tap_gain[XP_REVERB_TAPS];
  /* The allpass sections' shared coefficient, cached from the device
     profile at init: section() below runs per-sample on just `rv` and has
     no rom/profile to read it from directly. */
  float allpass_g;
  uint8_t character_index;
  float damp_state[2];
  float tank_return;             /* half 2's output, held for half 1 */
  float pre_fb, pre_in, pre_state;
  /* Predelay, single-module only. The firmware patches ERAM address
     `0x3000 + 32*p`, and one address unit is one sample at 32 kHz, so
     32 units is a millisecond and the parameter is its own value in
     milliseconds - 0..127, as the manual prints it. */
  float *pre_delay_buf;
  size_t pre_delay_len, pre_delay_pos, pre_delay_taps;
  /* set from a decay time measured on hardware, not from a guessed curve;
     see the note in the source */
  float decay[2];
  float damp[2];                 /* the pole of each half's one-pole */
  /* the decay the parameters ask for, in seconds, for reporting */
  double target_t60;
  float level;
  float trim;                    /* the character's own return trim */
  float wet_gain_left, wet_gain_right;
  double output_rate;
  bool active;
  /* See common/rest.h. Kept by reverb_idle(); reverb_process() ends it. */
  struct xp_rest rest;
};

#ifdef __cplusplus
}

namespace EmuSC { namespace Xp {

// Reverb for the XP-generation-1 engine (see engines/xp/README.md). The
// plain C types above are shared, unrenamed, with EmuSC::Xp::Device
// (device.h), which embeds struct xp_reverb by value, and with
// xp_reverb_test.c, which reads it directly.

bool reverb_read_character(const struct xp_rom *rom, uint8_t character,
                            struct xp_reverb_character *out);

/* The pre-LPF's eight settings, as a one-pole (`M-010`): the feedback
 * coefficient is p/8 and the input coefficient is 1 - 1/64 - p/8, so p = 0 is
 * an exact bypass and every other entry leaks one part in 64. */
bool reverb_pre_lpf(uint8_t p, float *feedback, float *input);

/* The eight tap gains, read from the DSP program's own coefficient RAM at
 * the tap instructions. They are not part of the character record - every
 * character shares them, and both program images carry the same eight. */
bool reverb_tap_gains(const struct xp_rom *rom, float gains[XP_REVERB_TAPS]);

/* One of the eight macro presets at `0x1583e + 8*macro`: character, pre-LPF,
 * level, time, delay feedback, the reserved byte the reverb block has at
 * `40 01 36`, and predelay, in that order. Writing the reverb macro address
 * copies these seven bytes over the rest of the block, exactly as writing
 * the delay macro copies its ten - SC88-CTL handler 0x3388 is the reverb
 * sibling of the delay's 0x342b and calls the same copy helper. */
bool reverb_macro(const struct xp_rom *rom, uint8_t macro, uint8_t out[7]);

bool reverb_init(struct xp_reverb *rv, const struct xp_rom *rom,
                  uint8_t character, double outputRate);
void reverb_destroy(struct xp_reverb *rv);
void reverb_reset(struct xp_reverb *rv);

/* `level`, `time` and `preLpf` are the GS parameters as received. The level
 * law is recovered (4*p); the mapping from `time` to a decay is not, and is
 * labelled provisional where it is applied. */
void reverb_set_params(struct xp_reverb *rv, uint8_t level, uint8_t time,
                        uint8_t preLpf);
/* 0..127 milliseconds. */
void reverb_set_predelay(struct xp_reverb *rv, uint8_t milliseconds);

/* Adds the reverb's stereo return to `stereo`, an interleaved buffer that
 * already holds the dry mix, from a mono send bus. */
void reverb_process(struct xp_reverb *rv, const float *send, float *stereo,
                     size_t frames);

/* True when the reverb is at rest and `send` is `frames` of zeros
   (common/rest.h): the positions are then stepped past the block and
   reverb_process() must not be called for it. What that call would have
   added to the mix is a zero in every frame, so a caller may use this only
   where the sign of a zero in the mix cannot reach its output. False means
   nothing was done and the block is reverb_process()'s. Anything that
   writes the reverb's state other than through this file's functions has
   to clear `rest` as well. */
bool reverb_idle(struct xp_reverb *rv, const float *send, size_t frames);

}}  // namespace EmuSC::Xp
#endif

#endif
