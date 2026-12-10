/* SPDX-License-Identifier: CC0-1.0 */

/* SlewCalc::tick_block() must give exactly what the same number of tick()
 * calls gives - multipliers, final level and final counter - at every speed,
 * and SlewCalc::counter_mask() must name every counter bit a speed reads.
 */
#include "slew_calc.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cstdint>
#include <initializer_list>

using namespace EmuSC;

namespace {

const int TARGETS[] = { 0x00, 0x01, 0x10, 0x40, 0x7f, 0x80, 0xc3, 0xff };
const int LEVELS[] = { 0x0000, 0x0001, 0x07fd, 0x1234, 0x3fff, 0x4000, 0x617d,
                       0x7ffe, 0x7fff };
const uint32_t COUNTERS[] = { 0x3fff, 0x3ff0, 0x2a5b, 0x1000, 0x0123, 0x0001,
                              0x0000 };

// One tick of every speed in the specialised family, from every level and
// every phase of the dither.
void check_single_ticks(void)
{
  for (int speed = 0xb0; speed <= 0xbf; speed++)
    for (int target : TARGETS)
      for (int level = 0; level <= 0x7fff; level++)
        for (uint32_t nibble = 0; nibble < 16; nibble++) {
          const uint16_t adjust = (uint16_t) ((target << 8) | speed);

          SlewCalc a, b;
          a.tv = b.tv = 0x3ff0 | nibble;
          uint16_t la = (uint16_t) level, lb = (uint16_t) level;
          int out;
          const int ref = a.tick(adjust, la, 0);
          b.tick_block(adjust, lb, 0, &out, 1);

          assert(out == ref);
          assert(lb == la);
          assert(b.tv == a.tv);
        }
}

// Whole control blocks at every speed, including the ones that take the
// general path, for each of the three users of the calculation.
void check_blocks(void)
{
  for (int speed = 0; speed <= 0xff; speed++)
    for (int target : TARGETS)
      for (int level : LEVELS)
        for (uint32_t counter : COUNTERS)
          for (int e = 0; e <= 2; e++) {
            const uint16_t adjust = (uint16_t) ((target << 8) | speed);

            SlewCalc a, b;
            a.tv = b.tv = counter;
            uint16_t la = (uint16_t) level, lb = (uint16_t) level;
            int ref[256], out[256];
            for (int i = 0; i < 256; i++)
              ref[i] = a.tick(adjust, la, e);
            b.tick_block(adjust, lb, e, out, 256);

            for (int i = 0; i < 256; i++)
              assert(out[i] == ref[i]);
            assert(lb == la);
            assert(b.tv == a.tv);
          }
}

// Counters that agree under the mask give the same block; and the mask is not
// wider than a block needs it to be for the family that repeats every block.
void check_counter_mask(void)
{
  for (int speed = 0; speed <= 0xff; speed++) {
    const uint16_t probe = (uint16_t) speed;
    const uint32_t mask = SlewCalc::counter_mask(probe);
    assert(mask == 0xf || mask == 0xfff);

    for (int target : { 0x00, 0x40, 0xc3, 0xff })
      for (int level : { 0x0000, 0x1234, 0x7fff })
        for (uint32_t counter : COUNTERS)
          for (uint32_t high : { 0x0000u, 0x1550u, 0x2aa0u, 0x3ff0u }) {
            const uint16_t adjust = (uint16_t) ((target << 8) | speed);

            SlewCalc a, b;
            a.tv = counter;
            b.tv = (counter & mask) | (high & ~mask & 0x3fff);
            uint16_t la = (uint16_t) level, lb = (uint16_t) level;
            int ra[256], rb[256];
            a.tick_block(adjust, la, 0, ra, 256);
            b.tick_block(adjust, lb, 0, rb, 256);

            for (int i = 0; i < 256; i++)
              assert(ra[i] == rb[i]);
            assert(la == lb);
          }
  }

  // 0xb4 is the speed the dynamic level slews at; a control block of 256
  // ticks leaves its masked counter where it was.
  assert(SlewCalc::counter_mask(0x40b4) == 0xf);
  assert(((0x3fffu - 256) & 0xf) == (0x3fffu & 0xf));
}

}  // namespace

int main()
{
  check_single_ticks();
  check_blocks();
  check_counter_mask();
  return 0;
}
