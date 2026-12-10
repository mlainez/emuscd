/* SPDX-License-Identifier: CC0-1.0 */
#include "engines/xp/tva.h"

#include "engines/xp/common/constants.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace EmuSC::Xp;

/* An envelope standing `periods` control periods into stage 1, on its way
   from `start` to `target` along the curve `word` decodes to. */
static struct xp_tva_envelope envelope_at(uint32_t start, uint32_t target,
                                          uint16_t word, double periods)
{
  struct xp_tva_envelope envelope;
  memset(&envelope, 0, sizeof envelope);
  envelope.active = true;
  envelope.stage = 1;
  envelope.start_q17 = start;
  envelope.current_q17 = start;
  envelope.targets_q17[1] = target;
  envelope.curve_words[1] = word;
  tva_curve_decode(word, envelope.curves + 1);
  envelope.stage_periods = periods;
  return envelope;
}

/* The fractions the engine hands a voice for one segment: the scheduler's
   clock from `clocks` on, a sample at a time, for as long as it stays
   inside the period. Returns how many, and the step between two. */
static size_t segment_fractions(double rate, double clocks, double *fractions,
                                size_t capacity, double *step)
{
  const double clockStep = kXpControlTimerHz / rate;
  size_t count = 0;
  *step = clockStep / kXpControlPeriodClocks;
  while (count < capacity && clocks < kXpControlPeriodClocks) {
    fractions[count++] = clocks / kXpControlPeriodClocks;
    clocks += clockStep;
  }
  return count;
}

/* The block against the per-sample call it stands in for, value by value,
   and the envelope it leaves behind against the one that call leaves.
   Returns how many values differed, for the cases that expect some. */
static size_t differences(const struct xp_tva_envelope *envelope,
                          const double *fractions, double step, size_t count,
                          bool withMargin, double margin)
{
  struct xp_tva_envelope stepped = *envelope, blocked = *envelope;
  uint32_t out[1024];
  size_t differing = 0;
  assert(count <= sizeof out / sizeof out[0]);
  if (withMargin)
    tva_envelope_render_block_margin_q17(nullptr, &blocked, fractions, step,
                                         count, out, margin);
  else
    tva_envelope_render_block_q17(nullptr, &blocked, fractions, step, count,
                                  out);
  for (size_t i = 0; i < count; ++i)
    if (out[i] !=
        tva_envelope_render_q17(nullptr, &stepped, fractions[i], step))
      ++differing;
  assert(!memcmp(&stepped.recurrence, &blocked.recurrence,
                 sizeof stepped.recurrence));
  assert(stepped.current_q17 == blocked.current_q17 &&
         stepped.stage_periods == blocked.stage_periods);
  return differing;
}

/* Every value of the block is the per-sample value, over the curves, gaps,
   stage ages, output rates and segment phases a render produces - and
   over ones it does not. */
static size_t sweep(void)
{
  static const double rates[] = {22050.0, 32000.0, 44100.0, 48000.0, 96000.0};
  static const uint16_t words[] = {
    0x0001, 0x0022, 0x0100, 0x0517, 0x0fff, 0x1001, 0x1022, 0x1517, 0x1fff,
    0x2022, 0x2517, 0x2fff, 0x3022, 0x3517, 0x3fff, 0x4022, 0x4517, 0x5fff,
    0x0000, 0x4000
  };
  static const uint32_t levels[] = {
    0, 1, 2, 5, 1000, 4097, 65536, 131071, 131072, 200000, 1048576
  };
  static const double periods[] = {0.0, 1.0, 2.0, 7.0, 100.0, 3000.0};
  static const double clocks[] = {0.0, 13.7, 2500.0, 2501.3, 9000.25};
  static double fractions[1024];
  size_t checked = 0;
  for (double rate : rates)
    for (uint16_t word : words)
      for (uint32_t start : levels)
        for (uint32_t target : levels)
          for (double age : periods)
            for (double from : clocks) {
              double step;
              const size_t count = segment_fractions(
                rate, from, fractions, sizeof fractions / sizeof fractions[0],
                &step);
              const struct xp_tva_envelope envelope =
                envelope_at(start, target, word, age);
              assert(differences(&envelope, fractions, step, count, false,
                                 0.0) == 0);
              checked += count;
            }
  return checked;
}

/* The states the block answers without a curve: an envelope that is over,
   and one that is not running. */
static void held(void)
{
  double fractions[64], step;
  const size_t count = segment_fractions(44100.0, 100.0, fractions, 64, &step);
  struct xp_tva_envelope envelope = envelope_at(500, 90000, 0x0517, 3.0);
  envelope.current_q17 = 4242;
  envelope.active = false;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
  envelope.active = true;
  envelope.stage = 4;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
}

/* Fractions that are not the arithmetic progression the recurrence is
   built on: a step other than the one given, a clock running backwards,
   fractions outside the period. The block has to notice and take the
   per-sample value; a recurrence run over these regardless is off by whole
   units of the envelope, not by a rounding. */
static void off_the_progression(void)
{
  static double fractions[512];
  const double step = 0.002;
  const struct xp_tva_envelope envelope =
    envelope_at(131072, 2000, 0x0517, 0.0);
  const size_t count = 400;

  for (size_t i = 0; i < count; ++i)
    fractions[i] = 0.01 + (double)i * step * 1.25;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
  for (size_t i = 0; i < count; ++i)
    fractions[i] = 0.9 - (double)i * step;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
  for (size_t i = 0; i < count; ++i)
    fractions[i] = 0.5 + (double)i * step * 2.0;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
  for (size_t i = 0; i < count; ++i)
    fractions[i] = -0.2 + (double)i * step;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
  for (size_t i = 0; i < count; ++i)
    fractions[i] = i % 7 ? 0.3 + (double)i * step : 0.3;
  assert(differences(&envelope, fractions, step, count, false, 0.0) == 0);
}

#ifndef EMUSC_LEGACY_DSP_FAST
/* The recurrence and the closed form are two roundings of one number, so
   they part exactly where that number sits on a rounding boundary. These
   segments are built to end there: the fraction at which the envelope
   crosses `k + 0.5`, and the few doubles either side of it, `lead` samples
   into a segment.

   With no margin the block takes the recurrence's rounding at every one of
   them, and some come out one unit off - which is what shows these
   segments reach the boundary at all. With its own margin it must not miss
   one: that margin is the only thing standing between the two results. */
static void boundary(size_t lead, size_t *unguarded, size_t *guarded,
                     size_t *tried)
{
  static const uint16_t words[] = {0x0100, 0x0517, 0x1517, 0x0040};
  const double step = (kXpControlTimerHz / 48000.0) / kXpControlPeriodClocks;
  static double fractions[512];
  assert(lead + 1 <= sizeof fractions / sizeof fractions[0]);
  for (uint16_t word : words) {
    struct xp_tva_curve curve;
    tva_curve_decode(word, &curve);
    for (int direction = 0; direction < 2; ++direction) {
      const uint32_t start = direction ? 3000 : 131072;
      const uint32_t target = direction ? 131072 : 3000;
      const uint32_t low = direction ? start : target;
      const uint32_t high = direction ? target : start;
      for (uint32_t k = low + 40; k + 40 < high; k += 53) {
        const double q = -std::log(((double)k + 0.5 - (double)target) /
                                   ((double)start - (double)target));
        const double age = std::floor(q / curve.rate);
        double at = q / curve.rate - age;
        if (at < (double)lead * step + 0.01 || at > 0.99)
          continue;
        for (int ulps = -4; ulps <= 4; ++ulps) {
          double last = at;
          for (int u = 0; u < (ulps < 0 ? -ulps : ulps); ++u)
            last = std::nextafter(last, ulps < 0 ? 0.0 : 1.0);
          for (size_t i = 0; i <= lead; ++i)
            fractions[i] = last - (double)(lead - i) * step;
          const struct xp_tva_envelope envelope =
            envelope_at(start, target, word, age);
          *unguarded += differences(&envelope, fractions, step, lead + 1,
                                    true, 0.0);
          *guarded += differences(&envelope, fractions, step, lead + 1,
                                  false, 0.0);
          ++*tried;
        }
      }
    }
  }
}
#endif

int main()
{
  const size_t checked = sweep();
  held();
  off_the_progression();
  printf("xp_tva_block_test: %zu envelope samples equal\n", checked);
#ifndef EMUSC_LEGACY_DSP_FAST
  size_t unguarded = 0, guarded = 0, tried = 0;
  boundary(1, &unguarded, &guarded, &tried);
  boundary(100, &unguarded, &guarded, &tried);
  printf("xp_tva_block_test: %zu boundary segments, %zu values off without "
         "the margin, %zu with it\n", tried, unguarded, guarded);
  assert(tried > 1000);
  assert(unguarded > 0);
  assert(guarded == 0);
#endif
  return 0;
}
