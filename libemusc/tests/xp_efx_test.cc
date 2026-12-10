/* SPDX-License-Identifier: CC0-1.0 */
/* The insert effect's program bank, checked against a held image.
 *
 * These are the invariants a subtly wrong reader satisfies only by
 * accident: that the bank's own arithmetic lands exactly on the type
 * table's address, that every program word fits the 28 bits the RAM test
 * implies, that every row of the table resolves to a slot base with its
 * coefficient image exactly one program image above it, and that the row
 * after the last is not an address at all.
 *
 * No opcode is interpreted here and none should be: what a DSP operation
 * computes is silicon behaviour and is not recovered (`U-R5-02`). This
 * checks the shape of the bank, not the sound of anything in it.
 *
 * Needs the device's own control ROM and reports skipped without it.
 */
#define _USE_MATH_DEFINES  /* M_PI, which ISO C++ does not declare */
#include "engines/xp/devices/jv1080.h"
#include "engines/xp/drive.h"
#include "engines/xp/efx.h"
#include "engines/xp/stereo_eq.h"
#include "engines/xp/spectrum.h"
#include "engines/xp/enhancer.h"
#include "engines/xp/phaser.h"
#include "engines/xp/rom.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

using namespace EmuSC::Xp;

#define SKIP 77

static std::vector<uint8_t> read_exact(const char *path, size_t expected)
{
  FILE *f = fopen(path, "rb");
  if (!f) {
    fprintf(stderr, "cannot open %s\n", path);
    exit(1);
  }
  std::vector<uint8_t> bytes(expected);
  size_t got = fread(bytes.data(), 1, expected, f);
  int extra = fgetc(f);
  fclose(f);
  if (got != expected || extra != EOF) {
    fprintf(stderr, "%s is not %zu bytes\n", path, expected);
    exit(1);
  }
  return bytes;
}

int main(void)
{
  const char *controlPath = getenv("JV1080_CONTROL_ROM");
  if (!controlPath || !*controlPath) {
    printf("JV1080_CONTROL_ROM unset - skipping\n");
    return SKIP;
  }

  std::vector<uint8_t> control =
    read_exact(controlPath, JV1080_PROFILE.romSize);
  struct xp_rom rom;
  assert(rom_init(&rom, control.data(), control.size()));
  const struct XpDeviceProfile *profile = xp_profile(&rom);
  assert(profile == &JV1080_PROFILE);

  /* The bank tiles up to the type table with nothing left over, and one
     slot holds exactly one program image and one coefficient image. */
  assert(profile->efxBankBase +
         (uint32_t)profile->efxSlotStride * profile->efxSlotCount ==
         profile->efxTypeTable);
  assert(4u * XP_EFX_PROGRAM_WORDS + 2u * XP_EFX_PROGRAM_WORDS ==
         profile->efxSlotStride);

  /* Every program word in every slot fits 28 bits. */
  for (unsigned s = 0; s < profile->efxSlotCount; ++s) {
    uint32_t base = profile->efxBankBase +
      (uint32_t)profile->efxSlotStride * s;
    for (unsigned i = 0; i < XP_EFX_PROGRAM_WORDS; ++i) {
      const uint8_t *p = rom.bytes + base + 4u * i;
      uint32_t w = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
        ((uint32_t)p[2] << 8) | p[3];
      assert((w >> 28) == 0u);
    }
  }

  /* Every type resolves, and between them they reach more than one slot
     but fewer than all of them - types share programs. */
  assert(efx_type_count(&rom) == profile->efxTypeCount);
  bool seen[256] = { false };
  unsigned distinct = 0;
  unsigned withSites = 0;
  for (unsigned t = 0; t < profile->efxTypeCount; ++t) {
    struct xp_efx_program program;
    assert(efx_program_load(&rom, t, &program));
    assert(program.slot < profile->efxSlotCount);
    if (!seen[program.slot]) {
      seen[program.slot] = true;
      ++distinct;
    }
    unsigned n = efx_program_sites(&program, NULL, 0);
    if (n)
      ++withSites;
    std::vector<struct xp_efx_site> sites(n ? n : 1);
    assert(efx_program_sites(&program, sites.data(), n) == n);
    for (unsigned i = 0; i < n; ++i)
      assert(sites[i].instruction + 1u < XP_EFX_PROGRAM_WORDS);
  }
  assert(distinct > 1 && distinct < profile->efxTypeCount);
  /* Some programs reach delay memory and some do not - an equaliser has no
     delay line - so neither extreme would be right. */
  assert(withSites > 0 && withSites < profile->efxTypeCount);

  /* The row after the last is not an address, so a reader walking past the
     table stops rather than loading rubbish. */
  {
    struct xp_efx_program program;
    assert(!efx_program_load(&rom, profile->efxTypeCount, &program));
  }

  /* THE OUTPUT ASSIGN'S SEND MASK, which is a real pass/fail rule that
     needs no effect to exist: routed anywhere but MIX, the insert's own
     chorus and reverb sends are EXACTLY zero, not merely small. */
  {
    bool anyNonZero = false;
    for (unsigned v = 0; v <= 127u; ++v) {
      unsigned mix = efx_send_level(&rom, XP_EFX_ASSIGN_MIX, v);
      if (mix)
        anyNonZero = true;
      /* the level itself is what MIX lets through, unmasked */
      assert(mix == efx_output_level(&rom, v));
      for (unsigned assign = 1u; assign <= 2u; ++assign)
        assert(efx_send_level(&rom, assign, v) == 0u);
    }
    /* and the table really does carry something, so the zeros above are
       the mask's doing and not an empty table's */
    assert(anyNonZero);
    assert(efx_output_level(&rom, 127u) > efx_output_level(&rom, 0u));
    /* out-of-range parameters read as nothing rather than off the end */
    assert(efx_output_level(&rom, 128u) == 0u);
  }

  /* THE CONVERSION TABLES. Every one lies inside the ROM, and the ones
     whose meaning is established carry their law. */
  {
    assert(efx_table_count(&rom) == profile->efxTableCount);
    for (unsigned t = 0; t < profile->efxTableCount; ++t) {
      unsigned n = 0, cols = 0;
      assert(efx_table_shape(&rom, t, &n, &cols));
      /* one word or a pair per value, except the coefficient rows: a
         shelf or peaking triple, STEREO-EQ's cut quad, 20 AmpType words,
         21 drive row words */
      assert(n && (cols == 1u || cols == 2u || cols == 3u || cols == 4u ||
                   cols == 20u || cols == 21u));
      uint16_t v = 0;
      assert(efx_table_value(&rom, t, n - 1u, cols - 1u, &v));
      assert(!efx_table_value(&rom, t, n, 0, &v));
      assert(!efx_table_value(&rom, t, 0, cols, &v));
    }
    assert(!efx_table_shape(&rom, profile->efxTableCount, NULL, NULL));

    uint16_t a = 0, b = 0;
    /* The level table runs from nothing to unity and never falls. */
    assert(efx_table_value(&rom, XP_EFX_TABLE_LEVEL, 0, 0, &a) && a == 0u);
    assert(efx_table_value(&rom, XP_EFX_TABLE_LEVEL, 127u, 0, &a) &&
           a == 0x1fffu);
    for (unsigned i = 0; i < 127u; ++i) {
      assert(efx_table_value(&rom, XP_EFX_TABLE_LEVEL, i, 0, &a));
      assert(efx_table_value(&rom, XP_EFX_TABLE_LEVEL, i + 1u, 0, &b));
      assert(a <= b);
    }
    /* The two delay tables are lengths in samples at the wave rate, and
       their tops are the figures the hardware recordings landed on: 3296
       samples is 103 ms and 16000 is 500 ms at 32 kHz. */
    assert(efx_table_value(&rom, XP_EFX_TABLE_PRE_DELAY, 127u, 0, &a) &&
           a == 3296u);
    assert(efx_table_value(&rom, XP_EFX_TABLE_DELAY, 126u, 0, &a) &&
           a == 16000u);
    for (unsigned i = 0; i < 126u; ++i) {
      assert(efx_table_value(&rom, XP_EFX_TABLE_DELAY, i, 0, &a));
      assert(efx_table_value(&rom, XP_EFX_TABLE_DELAY, i + 1u, 0, &b));
      assert(a <= b);
    }
    /* HF damp is a one-pole's two coefficients summing to unity, on every
       row but the last - which is the bypass, and is a unity coefficient
       under the shift field rather than a pair. */
    for (unsigned i = 0; i < 17u; ++i) {
      assert(efx_table_value(&rom, XP_EFX_TABLE_HF_DAMP, i, 0, &a));
      assert(efx_table_value(&rom, XP_EFX_TABLE_HF_DAMP, i, 1, &b));
      assert((unsigned)a + b == 0x1fffu);
    }
    assert(efx_table_value(&rom, XP_EFX_TABLE_HF_DAMP, 17u, 0, &a) &&
           a == 0x5000u);
    assert(efx_table_value(&rom, XP_EFX_TABLE_HF_DAMP, 17u, 1, &b) &&
           b == 0u);
    /* Pan is quadrature-like: hard over at both ends, and the two sides'
       squares sum to about unity everywhere. */
    assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, 0, 0, &a) &&
           a == 0x1fffu);
    assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, 0, 1, &b) && b == 0u);
    assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, 127u, 0, &a) && a == 0u);
    assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, 127u, 1, &b) &&
           b == 0x1fffu);
    for (unsigned i = 0; i < 128u; ++i) {
      assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, i, 0, &a));
      assert(efx_table_value(&rom, XP_EFX_TABLE_PAN, i, 1, &b));
      double q = ((double)a * a + (double)b * b) / (8191.0 * 8191.0);
      assert(q > 0.95 && q < 1.15);
    }
  }

  /* THE SOURCE SELECTOR'S DISCONTINUITY. The manual prints the choices as
     PERFORM, 1-9, 11-16 with 10 absent, and the firmware's arithmetic
     skips to match: images 0..8 for selectors 1..9, then images 10..15 for
     selectors 10..15. Image 9 - the rhythm part - is unreachable, which is
     the shape of the thing and is why the skip is not a typo. */
  {
    bool own = false;
    unsigned image = 0xffffu;
    assert(efx_resolve_source(0, &own, &image));
    assert(own && image == 0xffffu);      /* untouched for PERFORM */
    bool reached[16] = { false };
    for (unsigned src = 1u; src <= 15u; ++src) {
      image = 0xffffu;
      assert(efx_resolve_source(src, &own, &image));
      assert(!own);
      assert(image == (src <= 9u ? src - 1u : src));
      assert(image < 16u);
      reached[image] = true;
    }
    for (unsigned i = 0; i < 9u; ++i)
      assert(reached[i]);
    assert(!reached[9]);                  /* the skip */
    for (unsigned i = 10u; i < 16u; ++i)
      assert(reached[i]);
    assert(!efx_resolve_source(16u, &own, &image));
  }

  /* THE DRIVE FAMILY. OVERDRIVE and DISTORTION are one program told apart
     by the value row alone, so every section but the ones the row writes
     comes out the same, and the row words are the ROM's
     (`08_effects/coefficient_tables.md`: CRAM[0x1A] +4 against -16). */
  {
    uint16_t w = 0;
    assert(efx_table_value(&rom, 19u, 0u, 18u, &w) && w == 0xC800u);
    assert(efx_table_value(&rom, 19u, 1u, 18u, &w) && w == 0xE000u);
    assert(efx_table_value(&rom, 19u, 0u, 19u, &w) && w == 0x0100u);
    assert(efx_table_value(&rom, 20u, 2u, 0u, &w) && w == 0x1000u);
    assert(!efx_table_value(&rom, 19u, 2u, 0u, &w));
    /* both shelves are an identity at 15: b0 = 1 (0x5000) */
    assert(efx_table_value(&rom, 21u, 15u, 0u, &w) && w == 0x5000u);
    assert(efx_table_value(&rom, 22u, 15u, 0u, &w) && w == 0x5000u);

    const uint8_t od[6] = { 127u, 64u, 2u, 15u, 15u, 60u };
    struct xp_drive a, b;
    assert(drive_set(&rom, &a, 0u, od));
    assert(drive_set(&rom, &b, 1u, od));
    assert(a.ready && b.ready && a.row == 0u && b.row == 1u);
    /* what the row does not touch is identical */
    assert(a.drive == b.drive && a.pan_left == b.pan_left &&
           a.trim == b.trim && a.amp_high.b0 == b.amp_high.b0 &&
           a.low_shelf.b0 == b.low_shelf.b0);
    /* the row gain is 12 dB apart and of opposite sign */
    assert(a.gain > 0.0f && b.gain < 0.0f && -b.gain == 4.0f * a.gain);
    /* the input block: a DC blocker whose pole is 1 - 2^-8 */
    assert(a.dc_block.b0 == 1.0f && a.dc_block.b1 == -1.0f &&
           a.dc_block.a1 == 1.0f - 1.0f / 256.0f &&
           b.dc_block.a1 == a.dc_block.a1);
    {
      struct xp_drive c = a;
      float in[64], outL[64], outR[64];
      for (unsigned i = 0; i < 64u; ++i)
        in[i] = 0.001f;
      for (unsigned i = 0; i < 100u; ++i)
        drive_process(&c, in, in, outL, outR, 64u);
      assert(fabsf(outL[63]) < 1e-6f && fabsf(outR[63]) < 1e-6f);
    }
    /* the stage: identity inside full scale, clamped outside, odd */
    assert(drive_curve(&a, 0.0f) == 0.0f);
    assert(drive_curve(&a, 0.5f) == 0.5f);
    assert(drive_curve(&a, 3.0f) == 1.0f);
    assert(drive_curve(&a, -3.0f) == -1.0f);
    /* a byte past its table is refused, and leaves the sections alone */
    const uint8_t bad[6] = { 127u, 64u, 127u, 15u, 15u, 60u };
    assert(!drive_parameter_valid(&rom, 2u, 127u));
    assert(drive_parameter_valid(&rom, 2u, 3u));
    assert(!drive_parameter_valid(&rom, 3u, 31u));
    assert(!drive_set(&rom, &a, 0u, bad));
    assert(a.ready && a.param[2] == 2u);
  }

  /* STEREO-EQ. The peaking frequency word is 2 sin(pi f / 32000) for the
     manual's 200 and 8000 Hz to the LSB; every shelf block is an identity
     at 15; the cut table ends exactly where the band index lists begin,
     which is what 1275 rows of four words at 0x03A646 imply. */
  {
    uint16_t w = 0;
    assert(efx_table_value(&rom, 25u, 0u, 0u, &w) && w == 0x0141u);
    assert(efx_table_value(&rom, 25u, 16u, 0u, &w) && w == 0x56A0u);
    for (unsigned t = 21u; t <= 24u; ++t)
      assert(efx_table_value(&rom, t, 15u, 0u, &w) && w == 0x5000u);
    assert(0x03A646u + 2u * 4u * 1275u == 0x03CE1Eu);

    const uint8_t factory[XP_STEREO_EQ_PARAMETERS] = {
      0u, 22u, 1u, 19u, 7u, 0u, 17u, 16u, 0u, 16u, 127u
    };
    struct xp_stereo_eq eq;
    memset(&eq, 0, sizeof eq);
    assert(stereo_eq_set(&rom, &eq, factory));
    assert(eq.ready && !eq.peak[0].flat && eq.peak[0].tap_current == 0.0f);
    /* level 127 is the full table word, 0x1FFF >> 4 = 511 of 512 */
    assert(eq.level == 511.0f / 512.0f);

    /* a flat band is an exact identity; a cut writes t0 and a boost not */
    uint8_t p[XP_STEREO_EQ_PARAMETERS];
    memcpy(p, factory, sizeof p);
    p[6] = 15u;
    p[9] = 0u;
    assert(stereo_eq_set(&rom, &eq, p));
    assert(eq.peak[0].flat && !eq.peak[1].flat);
    assert(eq.peak[1].tap_current != 0.0f);
    float in[64] = { 1.0f }, outL[64], outR[64];
    struct xp_stereo_eq one = eq;
    one.low_shelf.b0 = one.high_shelf.b0 = 1.0f;
    one.low_shelf.b1 = one.high_shelf.b1 = 0.0f;
    one.low_shelf.a1 = one.high_shelf.a1 = 0.0f;
    one.peak[1].flat = true;
    one.level = 1.0f;
    stereo_eq_process(&one, in, in, outL, outR, 64);
    for (unsigned k = 0; k < 64u; ++k)
      assert(outL[k] == in[k] && outR[k] == in[k]);

    /* out of range refused, the effect left as it was */
    p[5] = 5u;
    assert(!stereo_eq_parameter_valid(5u, 5u));
    assert(!stereo_eq_set(&rom, &eq, p));
    assert(eq.param[5] == 0u);
  }

  /* SPECTRUM. The eight frequency index bytes are 250 .. 8000 Hz; with
     every band flat the chain is the mono sum, panned and levelled; a bad
     byte is refused and leaves the effect as it was. */
  {
    static const uint8_t kIndex[8] = { 1u, 4u, 7u, 8u, 10u, 12u, 13u, 16u };
    for (unsigned i = 0; i < 4u; ++i) {
      uint16_t w = 0;
      assert(efx_table_value(&rom, 29u, 0u, i, &w));
      assert((w >> 8) == kIndex[2u * i] && (w & 0xffu) == kIndex[2u * i + 1u]);
    }
    const uint8_t factory[XP_SPECTRUM_PARAMETERS] = {
      19u, 20u, 19u, 18u, 21u, 20u, 21u, 20u, 4u, 64u, 114u
    };
    struct xp_spectrum sp;
    memset(&sp, 0, sizeof sp);
    assert(spectrum_set(&rom, &sp, factory));
    assert(sp.ready && !sp.band[0].flat);
    /* the pan pair at 64 is 377 and 380 of 512 */
    assert(sp.pan_left == 377.0f / 512.0f && sp.pan_right == 380.0f / 512.0f);

    uint8_t p[XP_SPECTRUM_PARAMETERS];
    memcpy(p, factory, sizeof p);
    for (unsigned i = 0; i < XP_SPECTRUM_BANDS; ++i)
      p[i] = 15u;
    p[9] = 0u;
    p[10] = 127u;
    assert(spectrum_set(&rom, &sp, p));
    float inL[32] = { 1.0f }, inR[32] = { 0.5f }, outL[32], outR[32];
    spectrum_process(&sp, inL, inR, outL, outR, 32);
    assert(outL[0] == (511.0f / 512.0f) * (511.0f / 512.0f) * 0.75f);
    assert(outR[0] == 0.0f);
    for (unsigned k = 1; k < 32u; ++k)
      assert(outL[k] == 0.0f && outR[k] == 0.0f);

    p[8] = 5u;
    assert(!spectrum_parameter_valid(8u, 5u));
    assert(!spectrum_set(&rom, &sp, p));
    assert(sp.param[8] == 4u && sp.param[9] == 0u);
  }

  /* ENHANCER. Slot 2's filter words are a highpass (-g, +g, a) with
     g = (1 + a) / 2 and a lowpass (b, b, a) with 2b + a = 1, both to the
     LSB, on each channel; the compound ENHANCER->DELAY (type 34) carries
     the same four sections. With Mix 0 and both shelves flat the effect is
     its Level. */
  {
    struct xp_efx_program en, compound;
    assert(efx_program_load(&rom, 5u, &en) && en.slot == 2u);
    assert(efx_program_load(&rom, 33u, &compound) && compound.slot == 20u);
    static const unsigned kHigh[2] = { 22u, 51u }, kLow[2] = { 33u, 62u };
    static const unsigned kCompoundHigh[2] = { 22u, 42u };
    static const unsigned kCompoundLow[2] = { 33u, 53u };
    for (unsigned c = 0; c < 2u; ++c) {
      int g = (int)en.cram[kHigh[c] + 1u];
      int minus_g = (int)en.cram[kHigh[c]] - 0x4000;
      int a = (int)en.cram[kHigh[c] + 2u];
      assert(minus_g == -g && abs(2 * g - (8192 + a)) <= 1);
      int b = (int)en.cram[kLow[c]];
      assert(en.cram[kLow[c] + 1u] == b &&
             abs(2 * b + (int)en.cram[kLow[c] + 2u] - 8192) <= 1);
      for (unsigned k = 0; k < 3u; ++k)
        assert(compound.cram[kCompoundHigh[c] + k] == en.cram[kHigh[c] + k] &&
               compound.cram[kCompoundLow[c] + k] == en.cram[kLow[c] + k]);
    }
    /* the corners are crossed: left's highpass pole is right's lowpass */
    assert(en.cram[24] == en.cram[64] && en.cram[53] == en.cram[35]);
    assert(en.cram[28] == 0xD000u && en.cram[30] == 0xD000u &&
           en.cram[32] == 0x0400u);

    const uint8_t factory[XP_ENHANCER_PARAMETERS] = { 88u, 97u, 20u, 23u, 111u };
    struct xp_enhancer e;
    memset(&e, 0, sizeof e);
    assert(enhancer_set(&rom, &e, factory));
    assert(e.ready && e.trim == 0.125f && e.drive > 0.0f);

    const uint8_t dry[XP_ENHANCER_PARAMETERS] = { 88u, 0u, 15u, 15u, 127u };
    assert(enhancer_set(&rom, &e, dry));
    float in[32], outL[32], outR[32];
    for (unsigned k = 0; k < 32u; ++k)
      in[k] = (k % 2u) ? 0.25f : -0.5f;
    enhancer_process(&e, in, in, outL, outR, 32);
    for (unsigned k = 0; k < 32u; ++k)
      assert(outL[k] == (511.0f / 512.0f) * in[k] && outR[k] == outL[k]);

    uint8_t bad[XP_ENHANCER_PARAMETERS] = { 88u, 97u, 31u, 23u, 111u };
    assert(!enhancer_parameter_valid(2u, 31u));
    assert(!enhancer_set(&rom, &e, bad));
    assert(e.param[1] == 0u);
  }

  /* PHASER: the Manual table is r = round(-512 a) for the owner's manual's
     Manual list, a being the first-order allpass coefficient whose phase
     lag at f is pi/8 - the first notch of eight stages. Every entry. */
  {
    unsigned n = 0;
    for (unsigned m = 0; m <= 125u; ++m) {
      double f = m < 20u ? 100.0 + 10.0 * m
               : m < 55u ? 300.0 + 20.0 * (m - 20u)
                         : 1000.0 + 100.0 * (m - 55u);
      double w = 2.0 * M_PI * f / 32000.0;
      double lo = -0.9999, hi = 0.9999;
      for (int it = 0; it < 60; ++it) {
        double a = 0.5 * (lo + hi);
        double lag = -(atan2(-sin(w), a + cos(w)) -
                       atan2(-a * sin(w), 1.0 + a * cos(w)));
        if (lag > M_PI / 8.0)
          lo = a;
        else
          hi = a;
      }
      uint16_t raw = 0;
      assert(efx_table_value(&rom, 4u, m, 0u, &raw));
      int r = raw & 0x3ff;
      if (r & 0x200)
        r -= 0x400;
      assert(fabs(r + 512.0 * 0.5 * (lo + hi)) <= 1.0);
      ++n;
    }
    assert(n == 126u);

    const uint8_t factory[XP_PHASER_PARAMETERS] = {
      55u, 5u, 107u, 79u, 127u, 97u, 127u
    };
    struct xp_phaser ph;
    memset(&ph, 0, sizeof ph);
    assert(phaser_set(&rom, &ph, factory));
    assert(ph.ready && ph.manual == -173.0f / 512.0f && ph.lfo_step == 157u);
    assert(ph.feedback == 3974.0f / 8192.0f && ph.mix == 8191.0f / 8192.0f);
    assert(fabsf(phaser_coefficient(&ph, 0.0f) - 0.9f * -173.0f / 512.0f) <
           1e-6f);

    /* Manual 32 at Depth 127 parks at the clamp, a = -0.9 */
    const uint8_t deep[XP_PHASER_PARAMETERS] = {
      32u, 5u, 127u, 79u, 127u, 64u, 127u
    };
    assert(phaser_set(&rom, &ph, deep));
    assert(phaser_coefficient(&ph, 1.0f) == -0.9f);

    /* Mix 0 is the dry signal, panned and levelled */
    const uint8_t dry[XP_PHASER_PARAMETERS] = {
      55u, 5u, 0u, 79u, 0u, 64u, 127u
    };
    assert(phaser_set(&rom, &ph, dry));
    float in[32], outL[32], outR[32];
    for (unsigned k = 0; k < 32u; ++k)
      in[k] = (k % 2u) ? 0.25f : -0.5f;
    phaser_process(&ph, in, in, outL, outR, 32);
    for (unsigned k = 0; k < 32u; ++k)
      assert(fabsf(outL[k] - ph.level * ph.pan_left * in[k]) < 1e-6f &&
             fabsf(outR[k] - ph.level * ph.pan_right * in[k]) < 1e-6f);

    assert(!phaser_parameter_valid(0u, 126u) &&
           phaser_parameter_valid(0u, 31u));
    uint8_t bad[XP_PHASER_PARAMETERS] = { 126u, 5u, 0u, 79u, 0u, 64u, 127u };
    assert(!phaser_set(&rom, &ph, bad));
    assert(ph.param[0] == 55u);
  }

  printf("efx: %u types over %u slots, %u of them reaching delay memory; "
         "sends masked to zero off MIX at all 128 levels; "
         "%u conversion tables\n",
         profile->efxTypeCount, distinct, withSites, profile->efxTableCount);
  return 0;
}
