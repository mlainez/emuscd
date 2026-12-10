/* SPDX-License-Identifier: CC0-1.0 */

/* smf::to_sample_portable() is num * rate / den rounded half up, exactly:
 * checked against hand-computed cases, against the identity
 * q * den <= num * rate + den / 2 < (q + 1) * den where the product fits 64
 * bits, and against to_sample() itself, which on a target with a 128-bit
 * integer is a different implementation.
 */
#include "../smf.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cstdint>
#include <cstdio>

namespace {

uint64_t state = UINT64_C(0x9e3779b97f4a7c15);

uint64_t next(void)
{
  state ^= state << 13;
  state ^= state >> 7;
  state ^= state << 17;
  return state;
}

}  // namespace

int main()
{
  assert(smf::to_sample_portable(0, 1, 48000) == 0);
  assert(smf::to_sample_portable(1, 2, 1) == 1);          // a tie rounds up
  assert(smf::to_sample_portable(1, 3, 1) == 0);
  assert(smf::to_sample_portable(2, 3, 1) == 1);
  assert(smf::to_sample_portable(1, 1000000, 48000) == 0);
  assert(smf::to_sample_portable(125, 12, 48000) == 500000);
  // A product past 64 bits: 2^62 * 2^10 / 2^20 = 2^52.
  assert(smf::to_sample_portable(UINT64_C(1) << 62, UINT64_C(1) << 20, 1024)
         == UINT64_C(1) << 52);
  // A divisor past 2^63, where doubling it would overflow.
  assert(smf::to_sample_portable(UINT64_C(0xc000000000000000),
                                 UINT64_C(0xc000000000000000), 7) == 7);

  const uint64_t rates[] = { 8000, 32000, 44100, 48000, 96000 };
  for (unsigned i = 0; i < 200000; i++) {
    const uint64_t rate = rates[i % 5];
    // Small enough that num * rate + den / 2 fits 64 bits.
    const uint64_t num = next() >> 20;
    const uint64_t den = (next() >> (20 + i % 40)) + 1;
    const uint64_t q = smf::to_sample_portable(num, den, rate);
    const uint64_t scaled = num * rate + den / 2;
    assert(q == scaled / den);
    assert(q == smf::to_sample(num, den, rate));

    // And with a product of up to 81 bits, against to_sample() alone.
    const uint64_t wide = next() >> (i % 16);
    const uint64_t divisor = (next() >> (i % 24)) | (UINT64_C(1) << 44);
    assert(smf::to_sample_portable(wide, divisor, rate) ==
           smf::to_sample(wide, divisor, rate));
  }
  std::puts("smf_to_sample_test: ok");
  return 0;
}
