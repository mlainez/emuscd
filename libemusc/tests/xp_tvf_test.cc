/* SPDX-License-Identifier: CC0-1.0 */
#include "engines/xp/tvf.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cmath>
#include <cstdlib>
#include <cstring>

using namespace EmuSC::Xp;

static void put16(uint8_t *p, uint16_t value)
{
  p[0] = (uint8_t)(value >> 8);
  p[1] = (uint8_t)value;
}

/* The cutoff word's anchor, from the two limit-table entries that fix it
   without rounding. f*f + f*q = 2 gives f = sqrt(2) at resonance index 0
   and f = 1 at index 64; with f = 2*sin(pi*fc/fs) those ceilings are
   fs/4 and fs/6 exactly. The ROM stores them as 0xf800 and 0xf000, which
   the firmware expands to the words below, so a word_to_hz that does not
   return fs/4 and fs/6 there is reading the table at the wrong anchor.
   Both equations are exact in integers, so the tolerance only has to
   clear double precision: 1e-6 octave is 60 times tighter than the one
   word unit that already breaks 28 entries of each table, and 1e9 times
   looser than the arithmetic's own error. */
static void check_anchor(void)
{
  const double fs = 32000.0;
  const double tol = 1e-6;                  /* octaves */

  assert(fabs(log2(tvf_word_to_hz(0x3e000) / (fs / 4.0))) < tol);
  assert(fabs(log2(tvf_word_to_hz(0x3c000) / (fs / 6.0))) < tol);
  assert(tvf_word_to_hz(0x40000) == fs / 2.0);
  assert(tvf_word_to_hz(0x40000 + 1) == fs / 2.0);

  /* One octave of word is one octave of sine, not of frequency: halving
     the sine from 1/2 does not halve 5333 Hz. */
  assert(tvf_word_to_hz(0x3c000 - 16384) <
         0.5 * tvf_word_to_hz(0x3c000));
}

/* Three samples of a step through one word's filter, on fresh state so the
   per-voice memo never answers for it. The second output is f*f, so these
   carry the coefficient itself rather than a clamp of it: resonance at the
   damping floor bounds f only above 1.93, which no word reaches below
   0.415 fs. */
static void step_response(void *user, uint32_t word, float out[3])
{
  struct xp_tvf_registers registers;
  struct xp_tvf_audio_state audio;
  std::memset(&registers, 0, sizeof registers);
  registers.frequency_current = word;
  registers.frequency_target = word;
  registers.resonance_current = 6554;
  tvf_audio_reset(&audio);
  for (unsigned n = 0; n < 3; ++n)
    out[n] = tvf_audio_process_provisional(user, &audio, &registers, 0.0,
                                           1.0f);
}

/* The shared coefficient table answers every word the register can hold
   exactly as the uncached computation does, both on the call that fills an
   entry and on every call that reads it back; and no word at any plausible
   host rate computes to the 0 that marks an entry empty. */
static void check_coefficient_table(void)
{
  const uint32_t lastWord = UINT32_C(0x7fff) << 3;
  struct xp_tvf_coefficients table;
  assert(tvf_coefficients_init(&table, 32000.0));
  for (uint32_t word = 0; word <= lastWord; ++word) {
    float direct[3], filled[3], cached[3];
    step_response(NULL, word, direct);
    step_response(&table, word, filled);
    assert(table.g[word] != 0.0f);
    step_response(&table, word, cached);
    assert(std::memcmp(direct, filled, sizeof direct) == 0);
    assert(std::memcmp(direct, cached, sizeof direct) == 0);
  }
  tvf_coefficients_destroy(&table);
  assert(table.g == NULL);

  static const double rates[] = {8000.0, 44100.0, 48000.0, 192000.0};
  for (double rate : rates) {
    assert(tvf_coefficients_init(&table, rate));
    for (uint32_t word = 0; word <= lastWord; ++word) {
      float filled[3], cached[3];
      step_response(&table, word, filled);
      assert(table.g[word] != 0.0f);
      step_response(&table, word, cached);
      assert(std::memcmp(filled, cached, sizeof filled) == 0);
    }
    tvf_coefficients_destroy(&table);
  }
}

/* The block call is the per-sample call over the same samples, bit for
   bit, in what it returns and in the state it leaves: a register settled,
   one still gliding in the first quarter of the period, each output type,
   the fixed tuple, with and without the shared table, and cut at every
   kind of place a segment is cut. */
static void check_block(void)
{
  static const uint32_t pairs[][2] = {
    {0x10000, 0x10000}, {0x10000, 0x14000}, {0x3a000, 0x02000},
    {0, 0x1fff8}, {0x1fff8, 0}, {0x123, 0x124}
  };
  static const uint32_t resonances[] = {0, 0x1000, 0x20000, 0x7f000, 0xfe000};
  static const uint16_t selects[] = {0x0000, 0x0400, 0x0800};
  static const size_t cuts[] = {1, 2, 7, 64, 353};
  static const double rates[] = {32000.0, 44100.0};
  static double fractions[2048];
  static float input[2048], stepped[2048], blocked[2048];
  const size_t count = sizeof input / sizeof input[0];
  uint32_t seed = 12345;
  for (size_t i = 0; i < count; ++i) {
    seed = seed * 1664525u + 1013904223u;
    input[i] = (float)(int32_t)(seed >> 8) / 16777216.0f - 0.5f;
    /* Six periods' worth, so every fraction from 0 to just under 1 comes
       round more than once. */
    fractions[i] = fmod((double)i * 0.0031, 1.0);
  }
  fractions[5] = -0.5;
  fractions[6] = 1.5;
  for (double rate : rates) {
    struct xp_tvf_coefficients table;
    assert(tvf_coefficients_init(&table, rate));
    for (int shared = 0; shared < 2; ++shared)
      for (const uint32_t *pair : pairs)
        for (uint32_t resonance : resonances)
          for (uint16_t select : selects)
            for (int fixed = 0; fixed < 2; ++fixed)
              for (size_t cut : cuts) {
                struct xp_tvf_registers registers;
                struct xp_tvf_audio_state one, many;
                void *user = shared ? &table : NULL;
                memset(&registers, 0, sizeof registers);
                registers.frequency_current = pair[0];
                registers.frequency_target = pair[1];
                registers.frequency_interpolation = 0x4100;
                registers.resonance_current = resonance;
                registers.filter_select = select;
                registers.fixed_tuple = fixed != 0;
                tvf_audio_reset(&one);
                tvf_audio_reset(&many);
                for (size_t i = 0; i < count; ++i)
                  stepped[i] = tvf_audio_process_provisional(
                    user, &one, &registers, fractions[i], input[i]);
                memcpy(blocked, input, sizeof blocked);
                for (size_t at = 0; at < count; at += cut)
                  tvf_audio_process_block_provisional(
                    user, &many, &registers, fractions + at, blocked + at,
                    count - at < cut ? count - at : cut);
                assert(!memcmp(stepped, blocked, sizeof stepped));
                assert(one.integrator_low == many.integrator_low &&
                       one.integrator_band == many.integrator_band &&
                       one.memo_valid == many.memo_valid &&
                       one.memo_word == many.memo_word &&
                       one.memo_g == many.memo_g &&
                       one.bound_valid == many.bound_valid &&
                       one.memo_resonance == many.memo_resonance &&
                       one.memo_bound == many.memo_bound);
              }
    tvf_coefficients_destroy(&table);
  }
}

int main()
{
  check_anchor();
  check_coefficient_table();
  check_block();

  static const uint8_t vectors[16] = {
    0x00, 0x00, 0x02, 0x00, 0xff, 0xff, 0xff, 0xff,
    0x00, 0x00, 0x01, 0xf4, 0x00, 0x00, 0x01, 0xf4
  };
  static const uint8_t first_directory[16] = {
    0x00, 0x00, 'P', 'i', 'a', 'n', 'o', ' ',
    '1', 'A', ' ', ' ', ' ', ' ', 0x03, 0xff
  };
  uint8_t *bytes = (uint8_t *)calloc(XP_CONTROL_ROM_SIZE, 1);
  uint8_t component_bytes[148u] = {0};  /* SC88_PROFILE.componentSize */
  struct xp_rom rom;
  struct xp_component component = {component_bytes, 0, 0};
  uint8_t tone_common[34u] = {0};       /* SC88_PROFILE.toneCommonSize */
  struct xp_tone tone = {tone_common, 0x40000, 1};
  const struct xp_tvf_controls neutral = {64, 64, 64, 64, 0};
  struct xp_tvf_registers registers;

  assert(bytes);
  memcpy(bytes, vectors, sizeof vectors);
  memcpy(bytes + 0x30000, first_directory, sizeof first_directory);
  assert(rom_init(&rom, bytes, XP_CONTROL_ROM_SIZE));

  component_bytes[0x3c] = 60;
  component_bytes[0x3d] = 12;
  component_bytes[0x3e] = 4;
  put16(bytes + 0x78702 + 60 * 2, 0x6000);
  put16(bytes + 0x78802 + 12 * 2, 0x5000);
  assert(tvf_prepare_registers(&rom, &component, -0x1000,
                                    &neutral, &registers));
  assert(registers.cutoff_index == 60);
  assert(registers.resonance_index == 12);
  /* Base and limit are both halved, so 0x6000 less 0x1000 of pre-base
     modulation becomes 0x2800 against a limit of 0x2800. The two must
     share a domain or the clamp compares nothing. */
  assert(registers.combined == 0x2800);
  assert(registers.base_value == 0x2800);
  assert(registers.frequency_current == 0x14000);
  assert(registers.frequency_target == 0x14000);
  assert(registers.frequency_interpolation == 0x4100);
  assert(registers.resonance_current == 12u << 11);
  assert(registers.resonance_target == 12u << 13);
  assert(registers.resonance_interpolation == 0x095f);
  assert(registers.filter_select == 0x0400);
  assert(!registers.fixed_tuple);

  /* `0x6ad0`..`0x6aff`, the matrix's cutoff term. The clamp is signed and
     symmetric at +-4000; full scale is two octaves of the base table's
     4096-per-octave word, which is what the constant 0x8312 was chosen
     for (`07_synthesis/tvf.md`). */
  assert(tvf_matrix_cutoff_term(0) == 0);
  assert(tvf_matrix_cutoff_term(4000) == 8191);
  assert(tvf_matrix_cutoff_term(-4000) == -8192);
  assert(tvf_matrix_cutoff_term(32767) == 8191);
  assert(tvf_matrix_cutoff_term(-32768) == -8192);
  assert(tvf_matrix_cutoff_term(2000) == 4095);
  assert(tvf_matrix_cutoff_term(-2000) == -4096);
  /* Both shifts floor, so the two signs are not mirror images; an
     implementation that rounded toward zero would read -2 and -4 here. */
  assert(tvf_matrix_cutoff_term(1) == 2);
  assert(tvf_matrix_cutoff_term(-1) == -3);
  assert(tvf_matrix_cutoff_term(-2) == -5);

  /* It enters where the key term does, before the base table's entry is
     added and before the halving - `0x6cbd`..`0x6cc9` builds RAM 30da
     from both. So one unit of matrix cutoff weighs exactly what one unit
     of key modulation does. */
  {
    struct xp_tvf_controls matrix = {64, 64, 64, 64, 0};
    struct xp_tvf_registers with_key;
    struct xp_tvf_registers with_matrix;
    component_bytes[0x3e] = 4;
    /* 0x6ad4..0x6afd turns 1000 into 2047. */
    matrix.matrix_cutoff = 1000;
    assert(tvf_matrix_cutoff_term(1000) == 2047);
    assert(tvf_prepare_registers(&rom, &component, 2047, &neutral,
                                      &with_key));
    assert(tvf_prepare_registers(&rom, &component, 0, &matrix,
                                      &with_matrix));
    assert(with_key.base_unshifted == with_matrix.base_unshifted);
    assert(with_key.base_value == with_matrix.base_value);
    /* And the two add, wrapping, rather than one replacing the other. */
    assert(tvf_prepare_registers(&rom, &component, -2047, &matrix,
                                      &with_matrix));
    assert(with_matrix.base_unshifted == 0x6000);
    /* A neutral matrix leaves the word exactly where it was. */
    matrix.matrix_cutoff = 0;
    assert(tvf_prepare_registers(&rom, &component, -0x1000, &matrix,
                                      &with_matrix));
    assert(with_matrix.combined == 0x2800);
  }

  /* The two LFO filter terms, `0x6b7a`..`0x6bd7` and `0x6c58`..`0x6cbb`.
     Full depth against a full-scale waveform reaches 4095, one octave in
     the accumulator and half an octave after its shift right one; the
     clamp is exactly the range the ROM's own tone bytes occupy, which
     span -4032..+4032 over all 1246 components and never wider. */
  assert(tvf_lfo_filter_term(0, 32767) == 0);
  assert(tvf_lfo_filter_term(4032, 32767) == 4095);
  assert(tvf_lfo_filter_term(32767, 32767) == 4095);
  assert(tvf_lfo_filter_term(-4032, 32767) == -4096);
  assert(tvf_lfo_filter_term(-32768, 32767) == -4096);
  assert(tvf_lfo_filter_term(4032, -32768) == -4096);
  assert(tvf_lfo_filter_term(2000, 32767) == 2031);
  assert(tvf_lfo_filter_term(2000, 16384) == 1015);
  /* A waveform word of zero leaves no borrow behind, so the term is zero
     and not the -1 the mixed-sign path would otherwise carry. */
  assert(tvf_lfo_filter_term(4032, 0) == 0);
  assert(tvf_lfo_filter_term(-4032, 0) == 0);
  /* Both shifts and the product's high word floor, so the signs are not
     mirror images. */
  assert(tvf_lfo_filter_term(1, 32767) == 0);
  assert(tvf_lfo_filter_term(-1, 32767) == -2);

  /* It joins the accumulator where the key and matrix terms do, before
     the base entry and before the halving (`0x6bd7`, `0x6cbb`), so one
     unit of it weighs exactly what one unit of key modulation does. */
  {
    struct xp_tvf_registers with_key;
    struct xp_tvf_registers with_lfo;
    component_bytes[0x3e] = 4;
    assert(tvf_prepare_registers(&rom, &component, 2031, &neutral,
                                      &with_key));
    assert(tvf_prepare_registers(
             &rom, &component, tvf_lfo_filter_term(2000, 32767),
             &neutral, &with_lfo));
    assert(with_key.base_unshifted == with_lfo.base_unshifted);
    assert(with_key.base_value == with_lfo.base_value);
  }

  component_bytes[0x3e] = 0xff;
  assert(tvf_prepare_registers(&rom, &component, 0, &neutral,
                                    &registers));
  assert(registers.frequency_current == 0);
  assert(registers.frequency_target == 0);
  assert(registers.resonance_current == 0x20000);
  assert(registers.resonance_target == 0x80000);
  assert(registers.filter_select == 0x0800);
  assert(registers.fixed_tuple);
  {
    struct xp_tvf_audio_state audio;
    float sample;
    tvf_audio_reset(&audio);
    sample = tvf_audio_process_provisional(
      NULL, &audio, &registers, 1.0, 0.25f);
    assert(sample == 0.25f);
  }

  component_bytes[0x3e] = 0;
  put16(component_bytes + 0x3a, 0x1000);
  put16(component_bytes + 0x48, 0x4000);
  put16(component_bytes + 0x4a, 0x4000);
  put16(component_bytes + 0x4c, 0x2000);
  put16(component_bytes + 0x4e, 0xe000);
  put16(component_bytes + 0x50, 0);
  component_bytes[0x54] = 0;
  component_bytes[0x55] = 1;
  component_bytes[0x56] = 1;
  component_bytes[0x57] = 1;
  put16(component_bytes + 0x5a, 0x1100);
  put16(component_bytes + 0x5c, 0x1100);
  put16(component_bytes + 0x40, 0x1200);
  put16(component_bytes + 0x42, 0x4000);
  put16(bytes + 0x1200 + 60 * 2, 0x4000);
  put16(bytes + 0x1543e + 2, 0x4000);
  put16(bytes + 0x1573e + 64 * 2, 0x0100);
  put16(bytes + 0x78802 + 12 * 2, 0xffff);
  {
    struct xp_tvf_envelope envelope;
    int16_t key_modulation;
    assert(tvf_key_modulation(&rom, &tone, &component, 60,
                                    &key_modulation));
    assert(key_modulation == 0x2000);
    put16(bytes + 0x1200 + 60 * 2, 0xc000);
    assert(tvf_key_modulation(&rom, &tone, &component, 60,
                                    &key_modulation));
    assert(key_modulation == -0x2000);
    assert(tvf_envelope_prepare(&rom, &tone, &component, 60, 100,
                                      false, &envelope));
    assert(envelope.depth == 0x3fff);
    assert(envelope.targets[0] == 0x0fff);
    assert(envelope.targets[1] == 0x07ff);
    assert(envelope.targets[2] == -0x0800);
    assert(envelope.stage == 1);
    assert(envelope.base == envelope.targets[0]);
    assert(envelope.current == envelope.targets[0]);
    assert(envelope.increments[1] == 0x4000);
    assert(tvf_envelope_advance(&envelope, 1));
    assert(envelope.current < envelope.targets[0]);
    assert(tvf_prepare_registers(&rom, &component, 0, &neutral,
                                      &registers));
    assert(tvf_update_frequency(&rom, envelope.current, &registers));
    assert(registers.frequency_target != registers.frequency_current);
    {
      struct xp_tvf_audio_state audio;
      float filtered;
      unsigned n;
      tvf_audio_reset(&audio);
      /* The forward-Euler low-pass reads its integrators before it
         writes them, so a cleared filter's first output is zero: the
         section carries one sample of delay and nothing else. Asserting
         instead that the first sample is already inside (0, 1) tests the
         trapezoidal form's instantaneous path, which this topology does
         not have. */
      filtered = tvf_audio_process_provisional(
        NULL, &audio, &registers, 0.5, 1.0f);
      assert(filtered == 0.0f);
      /* The corner these registers ask for is low enough that the step
         takes tens of thousands of samples to arrive; the count is what
         it takes, not a round number. */
      for (n = 0; n < 262144; ++n) {
        filtered = tvf_audio_process_provisional(
          NULL, &audio, &registers, 0.5, 1.0f);
        assert(filtered > -1.0f && filtered < 2.0f);
      }
      /* Held at one a low-pass settles on one: the section is unity at
         DC, which is the property that says the coefficients are paired
         correctly. */
      assert(filtered > 0.999f && filtered < 1.001f);
      /* Type code 2 takes the high-pass output of the same section, and
         a high-pass is zero at DC. Same registers, same input, opposite
         limit: this is what separates the two readings of the code, and
         it fails if code 2 ever falls back to the low-pass. */
      registers.filter_select = 0x0800;
      tvf_audio_reset(&audio);
      for (n = 0; n < 262144; ++n) {
        filtered = tvf_audio_process_provisional(
          NULL, &audio, &registers, 0.5, 1.0f);
        assert(filtered > -1.0f && filtered < 2.0f);
      }
      assert(filtered > -0.001f && filtered < 0.001f);
      /* Code 0 and code 1 keep the low-pass. */
      registers.filter_select = 0x0400;
      tvf_audio_reset(&audio);
      for (n = 0; n < 262144; ++n)
        filtered = tvf_audio_process_provisional(
          NULL, &audio, &registers, 0.5, 1.0f);
      assert(filtered > 0.999f && filtered < 1.001f);
    }
    {
      struct xp_tvf_release release;
      component_bytes[0x58] = 1;
      put16(component_bytes + 0x52, 0xc000);
      assert(tvf_release_prepare(
        &rom, &tone, &component, 60, envelope.depth, &release));
      assert(release.target == -0x1000);
      assert(release.increment == 0x4000);
      assert(tvf_release_set_pedal(
        &rom, 0, false, false, false, &release));
      assert(!release.scale_enabled && release.active);
      assert(tvf_release_advance(&release, 1));
      assert(release.phase == 0x4000);
      assert(release.current == -0x0400);
      assert(tvf_release_advance(&release, 3));
      assert(release.current == release.target && !release.active);
    }
  }

  free(bytes);
  return 0;
}
