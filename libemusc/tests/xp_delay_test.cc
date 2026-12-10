/* SPDX-License-Identifier: CC0-1.0 */
#include "engines/xp/delay.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cmath>
#include <cstdlib>
#include <cstring>

using namespace EmuSC::Xp;

/* The recovered laws, against the firmware's own arithmetic. The topology
   is a labelled choice and is not asserted; the numbers are. */
int main()
{
  uint8_t *bytes = (uint8_t *)calloc(XP_CONTROL_ROM_SIZE, 1);
  static const uint8_t vectors[16] = {
    0, 0, 2, 0, 255, 255, 255, 255, 0, 0, 1, 244, 0, 0, 1, 244
  };
  struct xp_rom rom;
  struct xp_delay dl;
  uint8_t p[10];
  uint8_t macro[10];
  unsigned i;

  assert(bytes);
  memcpy(bytes, vectors, sizeof vectors);
  memcpy(bytes + 0x30000, "\0\0Piano 1A    \3\377", 16);
  assert(rom_init(&rom, bytes, XP_CONTROL_ROM_SIZE));

  /* the centre-time table is `0x8000 + floor(ms * 32)` over its 115 public
     entries, so 100 ms at index 80 and one second at index 0x73 */
  bytes[0x15fb4 + 80 * 2] = 0x8c;
  bytes[0x15fb4 + 80 * 2 + 1] = 0x80;          /* 100.00 ms */
  bytes[0x165ca + 0x18 * 2] = 0x01;
  bytes[0x165ca + 0x18 * 2 + 1] = 0x00;        /* unity */
  bytes[0x165ca + 0x30 * 2] = 0x02;
  bytes[0x165ca + 0x30 * 2 + 1] = 0x00;        /* twice */

  assert(delay_init(&dl, 32000.0, &SC88_PROFILE));

  p[0] = 0; p[1] = 80; p[2] = 0x18; p[3] = 0x30;
  p[4] = 127; p[5] = 127; p[6] = 127; p[7] = 127; p[8] = 64; p[9] = 0;
  assert(delay_set_params(&rom, &dl, p));
  /* 100 ms at 32 kHz is 3200 samples; the right tap is twice the centre */
  assert(fabs(dl.centre_samples - 3200.0) < 1e-6);
  assert(fabs(dl.left_samples - 3200.0) < 1e-6);
  assert(fabs(dl.right_samples - 6400.0) < 1e-6);
  /* level 127 is 127/128, and the overall level follows the reverb's law */
  assert(fabs(dl.centre_level - 127.0 / 128.0) < 1e-6);
  assert(fabs(dl.overall - 508.0 / 512.0) < 1e-6);
  /* feedback is bipolar about 64 and exactly zero there */
  assert(dl.feedback == 0.0f);
  p[8] = 0;
  assert(delay_set_params(&rom, &dl, p));
  assert(fabs(dl.feedback + 0.96875) < 1e-6);
  p[8] = 127;
  assert(delay_set_params(&rom, &dl, p));
  assert(dl.feedback > 0.95f && dl.feedback < 1.0f);

  /* A tap on a whole sample is that sample, bit for bit and sign for sign
     the sum the interpolation would have formed. The reference below forms
     that sum for every tap; the input is short dyadic fractions with zeros
     of both signs among them and the loop is open, so every product in
     either version is exact and the comparison does not depend on how a
     compiler fuses them. */
  {
    enum { N = 9000 };
    static float in[N], got[N * 2], gotSend[N], want[N * 2], wantSend[N];
    static float line[N];
    static const unsigned back[3] = { 3200, 3200, 6400 };
    float preState = 0.0f;
    unsigned seed = 7u, k, t;
    p[8] = 64;
    p[9] = 64;
    assert(delay_set_params(&rom, &dl, p));
    assert(dl.feedback == 0.0f && dl.pre_fb == 0.0f && dl.pre_in == 1.0f);
    assert(dl.centre_tap.frac == 0.0 && dl.left_tap.frac == 0.0 &&
           dl.right_tap.frac == 0.0);
    delay_reset(&dl);
    for (k = 0; k < N; ++k) {
      seed = seed * 1664525u + 1013904223u;
      unsigned pick = (seed >> 9) & 7u;
      in[k] = pick == 0 ? 0.0f : pick == 1 ? -0.0f
        : (float)((int)((seed >> 12) & 1023u) - 511) / 512.0f;
    }
    /* The mix the delay adds into starts at -0, the one value an added
       zero's sign shows through. */
    for (k = 0; k < N; ++k)
      got[k * 2] = got[k * 2 + 1] = gotSend[k] = -0.0f;
    delay_process(&dl, in, got, gotSend, N);
    for (k = 0; k < N; ++k) {
      float tap[3];
      for (t = 0; t < 3; ++t) {
        /* the sample `back` frames ago and the one after it, weighted one
           and zero; before the line has filled, its cleared memory */
        float b0 = k >= back[t] ? line[k - back[t]] : 0.0f;
        float b1 = k + 1 >= back[t] && k + 1 - back[t] < k
          ? line[k + 1 - back[t]] : 0.0f;
        tap[t] = (float)(1.0 * b0 + 0.0 * b1);
      }
      preState = dl.pre_in * in[k] + dl.pre_fb * preState;
      line[k] = preState + dl.feedback * tap[0];
      float outL = dl.overall * (dl.centre_level * tap[0] +
                                 dl.left_level * tap[1]);
      float outR = dl.overall * (dl.centre_level * tap[0] +
                                 dl.right_level * tap[2]);
      want[k * 2] = -0.0f + outL;
      want[k * 2 + 1] = -0.0f + outR;
      wantSend[k] = -0.0f + 0.5f * 0.5f * (outL + outR);
    }
    assert(memcmp(got, want, sizeof got) == 0);
    assert(memcmp(gotSend, wantSend, sizeof gotSend) == 0);
    /* and the taps did read something */
    assert(got[(3200 + 2) * 2] != 0.0f || got[(3200 + 3) * 2] != 0.0f);
  }

  /* index zero is outside the public centre-time range and is refused
     rather than treated as a time */
  p[1] = 0;
  assert(!delay_set_params(&rom, &dl, p));
  p[1] = 0x74;
  assert(!delay_set_params(&rom, &dl, p));

  /* a macro is ten bytes copied over pre-LPF through reverb send */
  for (i = 0; i < 10; ++i)
    bytes[0x158be + 16 * 4 + i] = (uint8_t)(i + 1);
  assert(delay_macro(&rom, 4, macro));
  for (i = 0; i < 10; ++i)
    assert(macro[i] == (uint8_t)(i + 1));
  assert(!delay_macro(&rom, 10, macro));

  delay_destroy(&dl);
  assert(!delay_init(&dl, 100.0, &SC88_PROFILE));
  free(bytes);
  return 0;
}
