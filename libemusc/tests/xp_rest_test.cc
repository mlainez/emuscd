/* SPDX-License-Identifier: CC0-1.0 */
/* The idle paths of the effects and the output stage (common/rest.h): an
   effect stepped past a block must leave everything as running it would
   have, up to the sign of a zero, and must never be stepped past a block
   while any value it carries is not a zero. Every case runs a twin - one
   copy always processed, one processed only when its idle call says no -
   and compares what the two produce. */
#include "engines/xp/chorus.h"
#include "engines/xp/delay.h"
#include "engines/xp/eq.h"
#include "engines/xp/output.h"
#include "engines/xp/reverb.h"
#include "engines/xp/common/float_convert.h"
#include "engines/xp/common/rest.h"
#include "engines/xp/devices/jv1080.h"

#include <cassert>
#include <cfloat>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace EmuSC::Xp;

namespace {

const unsigned kPointers = 0x1595eu;
const unsigned kPage = 0x10000u;
const unsigned kImage0Cram = 0x78b02u + 0x480u;
const unsigned kMaxBlock = 700;

void put16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)v;
}

struct Random {
  unsigned seed;
  unsigned next()
  {
    seed = seed * 1664525u + 1013904223u;
    return seed >> 8;
  }
  float sample() { return (float)(next() & 0xffffu) / 32768.0f - 1.0f; }
  /* a mix sample: mostly signal, with zeros of both signs among it */
  float mix()
  {
    unsigned pick = next() & 7u;
    return pick == 0 ? 0.0f : pick == 1 ? -0.0f : sample();
  }
};

/* A control ROM carrying one reverb character, the reverb tap gains and
   the delay tables - what the effects' own tests build, in one place. */
uint8_t *buildRom(struct xp_rom *rom)
{
  static const uint8_t vectors[16] = {
    0, 0, 2, 0, 255, 255, 255, 255, 0, 0, 1, 244, 0, 0, 1, 244
  };
  static const unsigned headWord[12] = {0, 2, 4, 6, 8, 10, 14, 16, 20, 22,
                                        26, 28};
  static const unsigned farWord[12] = {1, 3, 5, 7, 9, 13, 15, 19, 21, 25,
                                       27, 31};
  static const unsigned tapWord[8] = {11, 17, 23, 29, 12, 18, 24, 30};
  static const unsigned len[12] = {100, 80, 40, 20, 60, 300, 50, 400,
                                   70, 320, 55, 380};
  uint8_t *bytes = (uint8_t *)calloc(XP_CONTROL_ROM_SIZE, 1);
  const uint32_t block = 0x15992u;
  unsigned head[12], at = 0;
  assert(bytes);
  memcpy(bytes, vectors, sizeof vectors);
  memcpy(bytes + 0x30000, "\0\0Piano 1A    \3\377", 16);
  assert(rom_init(rom, bytes, XP_CONTROL_ROM_SIZE));
  put16(bytes + kImage0Cram + 2 * 131, 0x1001);
  for (unsigned i = 1; i < 8; ++i)
    put16(bytes + kImage0Cram + 2 * (131 + 2 * i), 0x5000);
  put16(bytes + kPointers, (uint16_t)(block - kPage));
  for (unsigned i = 0; i < 8; ++i) {
    put16(bytes + block + 4 * i, i == 3 ? 0x0000 : 0x3000);
    put16(bytes + block + 4 * i + 2, i == 3 ? 0x0000 : 0x1000);
  }
  put16(bytes + block + 32, 0x0800);
  put16(bytes + block + 34, 0x3300);
  put16(bytes + block + 36, 0x0f80);
  put16(bytes + block + 38, 0x3700);
  for (unsigned i = 0; i < 12; ++i) {
    head[i] = at;
    put16(bytes + block + 2 * (20 + headWord[i]), (uint16_t)at);
    at += len[i];
    put16(bytes + block + 2 * (20 + farWord[i]), (uint16_t)(at - 1));
  }
  for (unsigned i = 0; i < 8; ++i) {
    unsigned b = 5 + 2 * (i % 4);
    put16(bytes + block + 2 * (20 + tapWord[i]),
          (uint16_t)(head[b] + (i < 4 ? 17 : 29)));
  }
  put16(bytes + block + 2 * 52, 32);
  /* delay: a 100 ms centre time and unity / double ratios */
  bytes[0x15fb4 + 80 * 2] = 0x8c;
  bytes[0x15fb4 + 80 * 2 + 1] = 0x80;
  bytes[0x165ca + 0x18 * 2] = 0x01;
  bytes[0x165ca + 0x30 * 2] = 0x02;
  return bytes;
}

/* Value equality: zeros of either sign are the same value. */
bool sameValues(const float *a, const float *b, size_t count)
{
  for (size_t i = 0; i < count; ++i)
    if (!(a[i] == b[i]))
      return false;
  return true;
}

/* One bus effect seen through what the twin needs of it. `process` adds
   to a stereo mix and, where the effect has one, to a second send. */
template <class Fx>
struct BusEffect {
  void (*process)(Fx *, const float *send, float *stereo, float *other,
                  size_t frames);
  bool (*idle)(Fx *, const float *send, size_t frames);
  bool (*sameState)(const Fx *, const Fx *);
};

struct TwinResult {
  size_t idled;      /* blocks the gated copy sat out */
  size_t blocks;
  bool idledFirst;   /* whether it sat out the first block */
};

/* Feeds both copies `frames` of input in blocks of uneven length - noise
   where `loud`, zeros otherwise - into a mix that already holds signal and
   zeros of both signs, and asserts the two mixes agree after every
   block. */
template <class Fx>
TwinResult runTwin(const BusEffect<Fx> &fx, Fx *always, Fx *gated,
                   size_t frames, bool loud, Random *random)
{
  static float send[kMaxBlock], mixA[kMaxBlock * 2], mixB[kMaxBlock * 2];
  static float otherA[kMaxBlock], otherB[kMaxBlock];
  TwinResult result = { 0, 0, false };
  size_t done = 0;
  while (done < frames) {
    size_t n = 1u + random->next() % kMaxBlock;
    if (n > frames - done)
      n = frames - done;
    for (size_t k = 0; k < n; ++k) {
      send[k] = loud ? random->sample() : 0.0f;
      mixA[k * 2] = mixB[k * 2] = random->mix();
      mixA[k * 2 + 1] = mixB[k * 2 + 1] = random->mix();
      otherA[k] = otherB[k] = random->mix();
    }
    fx.process(always, send, mixA, otherA, n);
    if (fx.idle(gated, send, n)) {
      ++result.idled;
      if (result.blocks == 0)
        result.idledFirst = true;
    } else {
      fx.process(gated, send, mixB, otherB, n);
    }
    ++result.blocks;
    assert(sameValues(mixA, mixB, n * 2));
    assert(sameValues(otherA, otherB, n));
    done += n;
  }
  assert(fx.sameState(always, gated));
  return result;
}

/* ---- reverb ---- */

void reverbProcess(struct xp_reverb *rv, const float *send, float *stereo,
                   float *, size_t frames)
{
  reverb_process(rv, send, stereo, frames);
}

bool reverbSame(const struct xp_reverb *a, const struct xp_reverb *b)
{
  return a->eram_pos == b->eram_pos && a->pre_delay_pos == b->pre_delay_pos &&
    a->pre_state == b->pre_state && a->tank_return == b->tank_return &&
    sameValues(a->damp_state, b->damp_state, 2) &&
    sameValues(a->eram, b->eram, a->eram_len) &&
    (!a->pre_delay_buf ||
     sameValues(a->pre_delay_buf, b->pre_delay_buf, a->pre_delay_len));
}

const BusEffect<struct xp_reverb> kReverb = { reverbProcess, reverb_idle,
                                              reverbSame };

void reverbPair(const struct xp_rom *rom, struct xp_reverb pair[2],
                uint8_t predelay)
{
  for (unsigned i = 0; i < 2; ++i) {
    assert(reverb_init(&pair[i], rom, 0, 32000.0));
    /* Time 0 is the shortest decay the register holds, so the tail gets
       to zero within the test. */
    reverb_set_params(&pair[i], 100, 0, 2);
    if (predelay)
      reverb_set_predelay(&pair[i], predelay);
  }
}

void testReverb(const struct xp_rom *rom)
{
  Random random = { 1u };
  struct xp_reverb pair[2];

  /* From reset it rests; signal ends that; the tail has to die before it
     rests again; a second note finds both copies in the same place. */
  for (unsigned predelay = 0; predelay <= 40; predelay += 40) {
    reverbPair(rom, pair, (uint8_t)predelay);
    TwinResult r = runTwin(kReverb, &pair[0], &pair[1], 5000, false, &random);
    assert(r.idled == r.blocks);
    r = runTwin(kReverb, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    r = runTwin(kReverb, &pair[0], &pair[1], 300, false, &random);
    assert(r.idled == 0);
    r = runTwin(kReverb, &pair[0], &pair[1], 400000, false, &random);
    assert(r.idled > 0);
    r = runTwin(kReverb, &pair[0], &pair[1], 3000, false, &random);
    assert(r.idled == r.blocks);
    r = runTwin(kReverb, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    (void)runTwin(kReverb, &pair[0], &pair[1], 20000, false, &random);
    reverb_reset(&pair[1]);
    reverb_reset(&pair[0]);
    r = runTwin(kReverb, &pair[0], &pair[1], 2000, false, &random);
    assert(r.idled == r.blocks);
    reverb_destroy(&pair[0]);
    reverb_destroy(&pair[1]);
  }

  /* No value it carries may be left out of the look at its state: with
     any one of them nonzero the first block of zeros is not sat out, and
     the twin still agrees while that value works its way through. The
     predelay line counts even at a predelay of zero, which is raised
     afterwards so that what the line held comes out. */
  static const float kPokes[3] = { 1e-3f, -1e-30f, 1e-44f };
  for (unsigned which = 0; which < 11; ++which)
    for (unsigned value = 0; value < 3; ++value) {
      reverbPair(rom, pair, 40);
      if (which >= 9)
        for (unsigned i = 0; i < 2; ++i)
          reverb_set_predelay(&pair[i], 0);
      for (unsigned i = 0; i < 2; ++i) {
        struct xp_reverb *rv = &pair[i];
        float *slot =
          which == 0 ? &rv->pre_state :
          which == 1 ? &rv->tank_return :
          which == 2 ? &rv->damp_state[0] :
          which == 3 ? &rv->damp_state[1] :
          which == 4 ? &rv->eram[0] :
          which == 5 ? &rv->eram[rv->eram_len / 2u] :
          which == 6 ? &rv->eram[rv->eram_len - 1u] :
          which == 7 || which == 9 ? &rv->pre_delay_buf[0] :
          &rv->pre_delay_buf[rv->pre_delay_len - 1u];
        *slot = kPokes[value];
      }
      TwinResult r = runTwin(kReverb, &pair[0], &pair[1], 6000, false,
                             &random);
      assert(!r.idledFirst);
      if (which >= 9) {
        for (unsigned i = 0; i < 2; ++i)
          reverb_set_predelay(&pair[i], 40);
        (void)runTwin(kReverb, &pair[0], &pair[1], 6000, false, &random);
      }
      reverb_destroy(&pair[0]);
      reverb_destroy(&pair[1]);
    }
}

/* ---- chorus ---- */

void chorusProcess(struct xp_chorus *ch, const float *send, float *stereo,
                   float *, size_t frames)
{
  chorus_process(ch, send, stereo, frames);
}

bool chorusSame(const struct xp_chorus *a, const struct xp_chorus *b)
{
  /* the phase bit for bit: it is a position, and it must have taken the
     same steps */
  return a->pos == b->pos && memcmp(&a->phase, &b->phase, sizeof a->phase) == 0 &&
    a->pre_state == b->pre_state && a->fb_hp_x1 == b->fb_hp_x1 &&
    a->fb_hp_y1 == b->fb_hp_y1 && sameValues(a->buf, b->buf, a->len);
}

const BusEffect<struct xp_chorus> kChorus = { chorusProcess, chorus_idle,
                                              chorusSame };

void chorusPair(struct xp_chorus pair[2], const struct XpDeviceProfile *profile)
{
  for (unsigned i = 0; i < 2; ++i) {
    assert(chorus_init(&pair[i], 32000.0, profile));
    /* a fast sweep, so the phase wraps many times while the chorus idles */
    chorus_set_params(NULL, &pair[i], 0x40, 0x08, 0x50, 0x60, 0x13, 2);
  }
}

void testChorus()
{
  /* chorus_idle() is never true where a double operation may round wider
     than a double (common/float_convert.h); the twin must agree there all
     the same. */
  const bool idles = XP_DOUBLE_ROUNDS_AS_DOUBLE;
  Random random = { 2u };
  struct xp_chorus pair[2];
  const struct XpDeviceProfile *profiles[2] = { &SC88_PROFILE,
                                                &JV1080_PROFILE };
  for (unsigned p = 0; p < 2; ++p) {
    chorusPair(pair, profiles[p]);
    TwinResult r = runTwin(kChorus, &pair[0], &pair[1], 5000, false, &random);
    assert(r.idled == (idles ? r.blocks : 0));
    assert(pair[1].phase != 0.0);
    r = runTwin(kChorus, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    r = runTwin(kChorus, &pair[0], &pair[1], 200, false, &random);
    assert(r.idled == 0);
    r = runTwin(kChorus, &pair[0], &pair[1], 600000, false, &random);
    /* The loop high-pass keeps a double that only reaches zero where
       denormals flush, so only the device without one is known to rest
       again. */
    if (p == 0 && idles) {
      assert(r.idled > 0);
      r = runTwin(kChorus, &pair[0], &pair[1], 3000, false, &random);
      assert(r.idled == r.blocks);
    }
    r = runTwin(kChorus, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    chorus_reset(&pair[0]);
    chorus_reset(&pair[1]);
    r = runTwin(kChorus, &pair[0], &pair[1], 2000, false, &random);
    assert(r.idled == (idles ? r.blocks : 0));
    chorus_destroy(&pair[0]);
    chorus_destroy(&pair[1]);
  }

  static const float kPokes[3] = { 1e-3f, -1e-30f, 1e-44f };
  for (unsigned which = 0; which < 8; ++which)
    for (unsigned value = 0; value < 3; ++value) {
      chorusPair(pair, &JV1080_PROFILE);
      for (unsigned i = 0; i < 2; ++i) {
        struct xp_chorus *ch = &pair[i];
        switch (which) {
        case 0: ch->pre_state = kPokes[value]; break;
        case 1: ch->fb_state_l = kPokes[value]; break;
        case 2: ch->fb_state_r = kPokes[value]; break;
        case 3: ch->fb_hp_x1 = kPokes[value]; break;
        case 4: ch->fb_hp_y1 = kPokes[value]; break;
        case 5: ch->buf[0] = kPokes[value]; break;
        case 6: ch->buf[ch->len / 2u] = kPokes[value]; break;
        default: ch->buf[ch->len - 1u] = kPokes[value]; break;
        }
      }
      TwinResult r = runTwin(kChorus, &pair[0], &pair[1], 6000, false,
                             &random);
      assert(!r.idledFirst);
      chorus_destroy(&pair[0]);
      chorus_destroy(&pair[1]);
    }
}

/* ---- delay ---- */

void delayProcess(struct xp_delay *dl, const float *send, float *stereo,
                  float *toReverb, size_t frames)
{
  delay_process(dl, send, stereo, toReverb, frames);
}

bool delaySame(const struct xp_delay *a, const struct xp_delay *b)
{
  return a->pos == b->pos && a->pre_state == b->pre_state &&
    sameValues(a->buf, b->buf, a->len);
}

const BusEffect<struct xp_delay> kDelay = { delayProcess, delay_idle,
                                            delaySame };

void delayPair(const struct xp_rom *rom, struct xp_delay pair[2], double rate)
{
  /* pre-LPF 3, 100 ms centre, both sides on, feedback 0.24, reverb send */
  static const uint8_t p[10] = { 3, 80, 0x18, 0x30, 127, 100, 90, 127, 80,
                                 64 };
  for (unsigned i = 0; i < 2; ++i) {
    assert(delay_init(&pair[i], rate, &SC88_PROFILE));
    assert(delay_set_params(rom, &pair[i], p));
    assert(pair[i].feedback > 0.2f && pair[i].feedback < 0.3f);
  }
}

void testDelay(const struct xp_rom *rom)
{
  Random random = { 3u };
  struct xp_delay pair[2];
  /* whole-sample taps at the chip's rate, fractional ones at 44.1 kHz */
  static const double kRates[2] = { 32000.0, 44100.0 };
  for (unsigned rate = 0; rate < 2; ++rate) {
    delayPair(rom, pair, kRates[rate]);
    TwinResult r = runTwin(kDelay, &pair[0], &pair[1], 5000, false, &random);
    assert(r.idled == r.blocks);
    r = runTwin(kDelay, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    r = runTwin(kDelay, &pair[0], &pair[1], 300, false, &random);
    assert(r.idled == 0);
    r = runTwin(kDelay, &pair[0], &pair[1], 900000, false, &random);
    assert(r.idled > 0);
    r = runTwin(kDelay, &pair[0], &pair[1], 3000, false, &random);
    assert(r.idled == r.blocks);
    r = runTwin(kDelay, &pair[0], &pair[1], 4000, true, &random);
    assert(r.idled == 0);
    delay_reset(&pair[0]);
    delay_reset(&pair[1]);
    r = runTwin(kDelay, &pair[0], &pair[1], 2000, false, &random);
    assert(r.idled == r.blocks);
    delay_destroy(&pair[0]);
    delay_destroy(&pair[1]);
  }

  static const float kPokes[3] = { 1e-3f, -1e-30f, 1e-44f };
  for (unsigned which = 0; which < 4; ++which)
    for (unsigned value = 0; value < 3; ++value) {
      delayPair(rom, pair, 32000.0);
      for (unsigned i = 0; i < 2; ++i) {
        struct xp_delay *dl = &pair[i];
        float *slot = which == 0 ? &dl->pre_state :
          which == 1 ? &dl->buf[0] :
          which == 2 ? &dl->buf[dl->len / 2u] : &dl->buf[dl->len - 1u];
        *slot = kPokes[value];
      }
      TwinResult r = runTwin(kDelay, &pair[0], &pair[1], 70000, false,
                             &random);
      assert(!r.idledFirst);
      delay_destroy(&pair[0]);
      delay_destroy(&pair[1]);
    }
}

/* ---- the stages the whole mix passes through ---- */

/* Runs `frames` through an always-processed and a gated copy of the
   equaliser and the output stage in series, as the device chains them,
   and asserts the emitted samples are the same BITS: the output stage is
   where a zero's sign stops. Returns how many blocks the output stage sat
   out. */
size_t runTail(struct xp_eq eq[2], struct xp_output out[2], size_t frames,
               unsigned kind, Random *random, size_t *blockCount = nullptr)
{
  static float a[kMaxBlock * 2], b[kMaxBlock * 2];
  size_t done = 0, idled = 0, blocks = 0;
  while (done < frames) {
    size_t n = 1u + random->next() % kMaxBlock;
    if (n > frames - done)
      n = frames - done;
    for (size_t i = 0; i < n * 2; ++i)
      a[i] = b[i] = kind == 0 ? random->sample()
        : (random->next() & 1u) ? -0.0f : 0.0f;
    eq_process(&eq[0], a, n);
    output_process(&out[0], a, n);
    if (!eq_idle(&eq[1], b, n))
      eq_process(&eq[1], b, n);
    if (output_idle(&out[1], b, n))
      ++idled;
    else
      output_process(&out[1], b, n);
    ++blocks;
    assert(memcmp(a, b, n * 2 * sizeof *a) == 0);
    done += n;
  }
  assert(out[0].hold_pos == out[1].hold_pos);
  if (blockCount)
    *blockCount = blocks;
  return idled;
}

void tailPair(struct xp_eq eq[2], struct xp_output out[2], unsigned sections)
{
  for (unsigned i = 0; i < 2; ++i) {
    eq_init(&eq[i]);
    /* shelves that are not the identity, so the state matters */
    eq[i].low.c0 = 1.25f;  eq[i].low.c1 = -1.125f;  eq[i].low.c2 = 0.875f;
    eq[i].high.c0 = 0.75f; eq[i].high.c1 = 0.125f;  eq[i].high.c2 = -0.25f;
    output_init(&out[i], 32000.0);
    out[i].sections = sections;
    for (unsigned s = 0; s < sections; ++s) {
      out[i].section[s].b0 = 0.5f;
      out[i].section[s].b1 = 0.25f;
      out[i].section[s].b2 = 0.125f;
      out[i].section[s].a1 = -0.25f;
      out[i].section[s].a2 = 0.0625f;
    }
    output_reset(&out[i]);
  }
}

void testTail()
{
  Random random = { 4u };
  struct xp_eq eq[2];
  struct xp_output out[2];

  for (unsigned sections = 0; sections < 2; ++sections) {
    tailPair(eq, out, sections);
    /* zeros of both signs from reset: every block sat out, every sample
       emitted +0 */
    size_t blocks = 0;
    assert(runTail(eq, out, 5000, 1, &random, &blocks) == blocks);
    assert(runTail(eq, out, 4000, 0, &random) == 0);
    /* The blocker's pole holds a denormal for ever where denormals do not
       flush, so nothing is asserted about resting again - only that the
       two copies keep emitting the same bits through the decay and into
       the next signal. */
    (void)runTail(eq, out, 200000, 1, &random);
    assert(runTail(eq, out, 4000, 0, &random) == 0);
  }

  /* Every value either stage carries, one at a time. */
  static const float kPokes[3] = { 1e-3f, -1e-30f, 1e-44f };
  const unsigned holdSlots = 2u * 2u * XP_OUTPUT_HOLD_TAPS;
  for (unsigned which = 0; which < 8u + 4u + 8u + holdSlots; ++which)
    for (unsigned value = 0; value < 3; ++value) {
      tailPair(eq, out, 1);
      bool eqPoke = which < 8u;
      for (unsigned i = 0; i < 2; ++i) {
        float *slot;
        if (which < 8u) {
          struct xp_eq_band *band = which < 4u ? &eq[i].low : &eq[i].high;
          slot = (which & 2u) ? &band->y1[which & 1u] : &band->x1[which & 1u];
        } else if (which < 12u) {
          slot = which < 10u ? &out[i].dc_x[which & 1u]
                             : &out[i].dc_y[which & 1u];
        } else if (which < 20u) {
          struct xp_output_biquad *bq = &out[i].section[0];
          unsigned w = which - 12u;
          float *group = w < 2u ? bq->x1 : w < 4u ? bq->x2
            : w < 6u ? bq->y1 : bq->y2;
          slot = &group[w & 1u];
        } else {
          slot = &out[i].hold_z[0][0] + (which - 20u);
        }
        *slot = kPokes[value];
      }
      const float zeros[2] = { 0.0f, -0.0f };
      if (eqPoke) {
        assert(!eq_idle(&eq[1], zeros, 1));
      } else {
        float block[2] = { 0.0f, -0.0f };
        struct xp_output probe = out[1];
        assert(!output_idle(&probe, block, 1));
      }
      (void)runTail(eq, out, 3000, 1, &random);
    }

  /* a disabled stage is never idle: it is not processed either, and the
     block must come through untouched */
  tailPair(eq, out, 0);
  {
    float block[2] = { 0.0f, 0.0f };
    eq[0].enabled = false;
    out[0].enabled = false;
    assert(!eq_idle(&eq[0], block, 1));
    assert(!output_idle(&out[0], block, 1));
  }
}

/* ---- the bookkeeping itself ---- */

void testRestThrough()
{
  struct xp_rest rest = { false, 0 };
  static float zeros[64], loud[64];
  unsigned looks = 0;
  bool zero = false;
  auto look = [&] { ++looks; return zero; };
  loud[63] = 1e-30f;

  assert(all_zero(zeros, 64) && !all_zero(loud, 64));
  zeros[5] = -0.0f;
  assert(all_zero(zeros, 64));
  loud[0] = NAN;
  assert(!all_zero(loud, 1));
  loud[0] = 0.0f;

  /* the state is not looked at until `memory` frames of zeros have gone
     by, and after a look that found it busy, not for another `memory` */
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 0);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 0);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 1);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 1);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 2);
  /* nonzero input starts the count again */
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 2);
  assert(!rest_through(&rest, loud, 64, 100, look) && looks == 2);
  assert(rest.quiet_frames == 0);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 2);
  assert(!rest_through(&rest, zeros, 64, 100, look) && looks == 2);
  /* found zero: resting, and not looked at again while zeros keep coming */
  zero = true;
  assert(rest_through(&rest, zeros, 64, 100, look) && looks == 3);
  assert(rest.resting);
  assert(rest_through(&rest, zeros, 64, 100, look) && looks == 3);
  /* any nonzero input ends it, whatever the state would say */
  assert(!rest_through(&rest, loud, 64, 100, look) && looks == 3);
  assert(!rest.resting);
  /* a block longer than the memory does not overflow the count */
  rest.quiet_frames = 0;
  zero = false;
  for (unsigned i = 0; i < 10; ++i)
    (void)rest_through(&rest, zeros, 64, 3, look);
  assert(rest.quiet_frames <= 3 + 64);

  assert(ring_forward(5, 3, 10) == 8 && ring_forward(5, 25, 10) == 0);
  assert(ring_back(5, 3, 10) == 2 && ring_back(5, 26, 10) == 9);
  assert(ring_back(0, 1, 31) == 30 && ring_back(0, 31, 31) == 0);
}

}  // namespace

int main()
{
  struct xp_rom rom;
  uint8_t *bytes = buildRom(&rom);
  testRestThrough();
  testReverb(&rom);
  testChorus();
  testDelay(&rom);
  testTail();
  free(bytes);
  return 0;
}
