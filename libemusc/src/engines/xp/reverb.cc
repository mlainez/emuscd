/* SPDX-License-Identifier: CC0-1.0 */
#include "reverb.h"

#include "common/constants.h"
#include "devices/sc88.h"

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace EmuSC { namespace Xp {

namespace {

/* The record's own geometry is the device's, in profile.h; these are only
   the shapes the struct fixes. */

uint16_t be16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

/* The XP coefficient law: a sign-extended 14-bit mantissa, thirteen bits
   fractional, scaled by the two-bit exponent bits 15:14 carry
   (kXpCoefficientShift, common/constants.h).

   CREDITED, AND SECONDARY. The formula is
   github.com/giulioz/roland-dsps's, admissible as a lead under the
   owner's ruling of 2026-08-30 (emusc-match TAINT-REGISTER T-008). Its
   origin is that source's prose, not a ROM read here, so it is neither
   firmware-exact nor confirmed. TASK-343 is the measurement that can
   confirm or refute it independently of the source: a chorus-feedback
   decay sweep on the live JV-1080 rig, which is that device's own
   suggested test. The SC-88 has no confirming oracle, so for this device
   the law is PERMANENTLY UNVERIFIED - labelled wherever it is used, and
   never promotable past a lead whatever TASK-343 returns. */
double xp(uint16_t raw)
{
  int value = raw & 0x3fff;
  if (value & 0x2000)
    value -= 0x4000;
  return (double)value * (double)(1u << kXpCoefficientShift[raw >> 14]) / 8192.0;
}

unsigned scaleAddr(unsigned addr, double scale)
{
  return (unsigned)((double)addr * scale + 0.5);
}

/* Every value the reverb carries from one frame to the next. */
bool stateIsZero(const struct xp_reverb *rv)
{
  if (rv->pre_state != 0.0f || rv->tank_return != 0.0f ||
      rv->damp_state[0] != 0.0f || rv->damp_state[1] != 0.0f)
    return false;
  /* The predelay line counts even while the predelay is zero and nothing
     reads it: the parameter can be raised later, and the read then lands
     on what the line holds. */
  if (rv->pre_delay_buf && !all_zero(rv->pre_delay_buf, rv->pre_delay_len))
    return false;
  return all_zero(rv->eram, rv->eram_len);
}

}  // namespace

bool reverb_tap_gains(const struct xp_rom *rom, float gains[XP_REVERB_TAPS])
{
  const struct XpDeviceProfile *profile = xp_profile(rom);
  if (!rom || !rom->bytes || !gains ||
      profile->reverbImage0Cram + 2u * 288u > rom->size)
    return false;
  for (unsigned i = 0; i < XP_REVERB_TAPS; ++i) {
    double g = xp(be16(rom->bytes + profile->reverbImage0Cram +
      2u * profile->tapInstruction[i]));
    /* Seven of the eight are exactly +1 and the first is +0.500122. A word
       outside this range is not a gain and the caller is told so rather
       than handed a number chosen here. */
    if (!(g > 0.0 && g <= 2.0))
      return false;
    gains[i] = (float)g;
  }
  return true;
}

bool reverb_read_character(const struct xp_rom *rom, uint8_t character,
                            struct xp_reverb_character *out)
{
  const struct XpDeviceProfile *profile = xp_profile(rom);
  if (!rom || !rom->bytes || !out || character >= profile->reverbCharacters)
    return false;
  const unsigned pointerBytes = profile->reverbPointerBytes;
  const uint32_t table = profile->reverbPointers +
    pointerBytes * (uint32_t)character;
  if (table + pointerBytes > rom->size)
    return false;
  uint32_t offset = be16(rom->bytes + table);
  if (pointerBytes == 4u) {
    offset = (offset << 16) | be16(rom->bytes + table + 2u);
    if (offset < profile->reverbPointerBase)
      return false;
    offset -= profile->reverbPointerBase;
  }
  uint32_t block = profile->reverbPage + offset;
  if (block + 2u * (uint32_t)profile->reverbRecordWords > rom->size)
    return false;
  std::memset(out, 0, sizeof *out);
  const uint8_t *rec = rom->bytes + block;
  /* words 0..15 are the eight coefficient pairs; an enabled one is exactly
     the allpass pair and a disabled one exactly zero, with nothing else
     appearing in those slots on any character (`M-008`). A disabled section
     still has its buffer, and runs as the plain delay that buffer is. */
  for (unsigned i = 0; i < 8; ++i) {
    const uint8_t *pair = rec + 2u * (profile->reverbAllpassWord + 2u * i);
    uint16_t a = be16(pair);
    uint16_t b = be16(pair + 2u);
    if (a == profile->reverbAllpassPairA && b == profile->reverbAllpassPairB) {
      out->allpass[profile->allpassBuffer[i]] = true;
      ++out->allpasses;
    }
  }
  /* The character's own input one-pole, where the record carries one. The
     pair is the input coefficient first and the pole second, and the two
     sum to unity - which is the check applied here rather than a shape
     assumed: a pair that does not sum to one is not this filter, and the
     input then runs on whatever the device's pre-LPF parameter says. */
  if (profile->reverbInputWord != XP_REVERB_WORD_NONE) {
    const uint8_t *pair = rec + 2u * profile->reverbInputWord;
    double a = xp(be16(pair));
    double b = xp(be16(pair + 2u));
    if (a > 0.0 && a <= 1.0 && b >= 0.0 && b < 1.0 &&
        a + b > 0.99 && a + b < 1.01) {
      out->input_in = (float)a;
      out->input_pole = (float)b;
    }
  }
  /* words 16..19 are the two damping pairs, one per tank half: they are the
     coefficients at CRAM (59, 58) and (74, 75), the slots immediately before
     each half's reads. Each pair is a one-pole whose POLE is its positive
     word and whose input coefficient is its negative one, and the two are
     kept here in the record's own order. Room 1 and Plate give their two
     halves different filters; Room 3, Hall 1 and Hall 2 give them the same
     one. A pair that is not two words of those two signs is not a filter,
     and the half then runs undamped rather than on coefficients chosen
     here - which is what Delay and Panning Delay leave behind. */
  for (unsigned i = 0; i < 2; ++i) {
    if (profile->reverbDampWord == XP_REVERB_WORD_NONE) {
      /* A device whose record carries no usable damping pair: the pair is
         a neutral default there and the damping arrives as a parameter
         instead, so the character itself passes the half through. */
      out->damp_input[i] = 0.0f;
      out->damp_pole[i] = 0.0f;
      continue;
    }
    const uint8_t *pair = rec + 2u * (profile->reverbDampWord + 2u * i);
    double a = xp(be16(pair));
    double b = xp(be16(pair + 2u));
    if (a > 0.0 && a < 0.99 && b < 0.0) {
      out->damp_input[i] = (float)a;
      out->damp_pole[i] = (float)(-b);
    } else {
      out->damp_input[i] = 0.0f;
      out->damp_pole[i] = 1.0f;
    }
  }
  /* words 20..51 are the 32 delay-memory addresses, in the program order of
     the instructions they patch. Twelve are buffer heads, twelve are the
     far-end reads that set the buffer lengths, and eight are the output
     taps. Which is which is the ERAM write-enable bit read off the program
     image (`M-173`), not a guess from the address values - that is the whole
     difference from sorting them and calling every gap a line. */
  uint16_t addr[32];
  for (unsigned i = 0; i < 32; ++i)
    addr[i] = be16(rec + 2u * (profile->reverbAddressWord + i));
  unsigned lo = 0xffffu;
  unsigned hi = 0u;
  for (unsigned i = 0; i < 32; ++i) {
    if (addr[i] < lo)
      lo = addr[i];
    if (addr[i] > hi)
      hi = addr[i];
  }
  for (unsigned i = 0; i < XP_REVERB_BUFFERS; ++i) {
    unsigned h = addr[profile->headWord[i]] - lo;
    unsigned f = addr[profile->farWord[i]] - lo;
    out->head[i] = (uint16_t)h;
    out->far[i] = (uint16_t)(f < h ? h : f);
  }
  for (unsigned i = 0; i < XP_REVERB_TAPS; ++i)
    out->tap[i] = (uint16_t)(addr[profile->tapWord[i]] - lo);
  out->extent = (uint16_t)(hi - lo);
  /* word 52, the one value the loader writes to a control register: this
     character's own return trim. See the field's note in the header. */
  /* 32 is this register's unity (its full scale is 512 and the trim is
     scaled by 16), so a device whose record carries no trim word returns
     its tank unattenuated and lets its level parameter do the work. */
  out->return_trim = profile->reverbTrimWord == XP_REVERB_WORD_NONE
    ? 32u
    : be16(rec + 2u * profile->reverbTrimWord);
  return hi > lo;
}

bool reverb_pre_lpf(uint8_t p, float *feedback, float *input)
{
  if (!feedback || !input || p > 7)
    return false;
  *feedback = (float)p / 8.0f;
  /* p = 0 is an exact bypass; every other entry is one part in 64 short of
     unity, which is what a filter inside a feedback path needs (`M-010`) */
  *input = p == 0 ? 1.0f : (1.0f - 1.0f / 64.0f - (float)p / 8.0f);
  return true;
}

/* The eight reverb macro presets, one 8-byte record each, of which the
 * firmware copies the first seven bytes over character..predelay. */
bool reverb_macro(const struct xp_rom *rom, uint8_t macro, uint8_t out[7])
{
  if (!rom || !rom->bytes || !out || macro > 7)
    return false;
  uint32_t base = xp_profile(rom)->reverbMacroTable + (uint32_t)macro * 8u;
  if (base + 7u > rom->size)
    return false;
  for (unsigned i = 0; i < 7; ++i)
    out[i] = rom->bytes[base + i];
  return true;
}

bool reverb_init(struct xp_reverb *rv, const struct xp_rom *rom,
                  uint8_t character, double outputRate)
{
  if (!rv || outputRate < 8000.0 || outputRate > 192000.0)
    return false;
  std::memset(rv, 0, sizeof *rv);
  if (!reverb_read_character(rom, character, &rv->character))
    return false;
  rv->allpass_g = xp_profile(rom)->reverbAllpassG;
  rv->character_index = character;
  rv->output_rate = outputRate;
  /* the addresses are in the engine's own 32 kHz samples */
  double scale = outputRate / kXpNativeRate;
  unsigned top = 0;
  for (unsigned i = 0; i < XP_REVERB_BUFFERS; ++i) {
    rv->head[i] = scaleAddr(rv->character.head[i], scale);
    rv->far[i] = scaleAddr(rv->character.far[i], scale);
    if (rv->far[i] < rv->head[i])
      rv->far[i] = rv->head[i];
    if (rv->far[i] > top)
      top = rv->far[i];
  }
  for (unsigned i = 0; i < XP_REVERB_TAPS; ++i) {
    rv->tap[i] = scaleAddr(rv->character.tap[i], scale);
    if (rv->tap[i] > top)
      top = rv->tap[i];
  }
  /* the whole graph lives in one delay memory, the way the chip holds it */
  rv->eram_len = top + 1u;
  rv->eram = (float *)std::calloc(rv->eram_len, sizeof *rv->eram);
  if (!rv->eram)
    return false;
  rv->eram_pos = 0;
  rv->rest.quiet_frames = rv->eram_len;
  /* The eight tap gains are in the program's coefficient RAM, not in the
     character record: +0.500122 on the first and exactly +1 on the other
     seven. A ROM that does not carry them leaves every tap at unity rather
     than at a set chosen here. */
  if (!reverb_tap_gains(rom, rv->tap_gain))
    for (unsigned i = 0; i < XP_REVERB_TAPS; ++i)
      rv->tap_gain[i] = 1.0f;
  reverb_set_params(rv, 64, 64, 3);
  if (rv->character.input_in > 0.0f) {
    rv->pre_in = rv->character.input_in;
    rv->pre_fb = rv->character.input_pole;
  }
  rv->active = true;
  return true;
}

void reverb_set_predelay(struct xp_reverb *rv, uint8_t milliseconds)
{
  if (!rv || milliseconds > 127)
    return;
  size_t want = (size_t)(milliseconds * rv->output_rate / 1000.0);
  if (!rv->pre_delay_buf || want + 2u > rv->pre_delay_len) {
    size_t len = (size_t)(128.0 * rv->output_rate / 1000.0) + 2u;
    float *grown = (float *)std::calloc(len ? len : 1u, sizeof *grown);
    if (!grown)
      return;
    std::free(rv->pre_delay_buf);
    rv->pre_delay_buf = grown;
    rv->pre_delay_len = len;
    rv->pre_delay_pos = 0;
  }
  rv->pre_delay_taps = want;
}

void reverb_destroy(struct xp_reverb *rv)
{
  if (!rv)
    return;
  std::free(rv->pre_delay_buf);
  std::free(rv->eram);
  std::memset(rv, 0, sizeof *rv);
}

void reverb_reset(struct xp_reverb *rv)
{
  if (!rv)
    return;
  if (rv->eram)
    std::memset(rv->eram, 0, rv->eram_len * sizeof *rv->eram);
  rv->eram_pos = 0;
  rv->damp_state[0] = rv->damp_state[1] = 0.0f;
  rv->tank_return = 0.0f;
  rv->pre_state = 0.0f;
  if (rv->pre_delay_buf)
    std::memset(rv->pre_delay_buf, 0,
                rv->pre_delay_len * sizeof *rv->pre_delay_buf);
  rv->pre_delay_pos = 0;
  rv->rest.resting = false;
  rv->rest.quiet_frames = rv->eram_len;
}

void reverb_set_params(struct xp_reverb *rv, uint8_t level, uint8_t time,
                        uint8_t preLpf)
{
  if (!rv)
    return;
  float fb, in;
  /* A character that carries its own input filter owns the input: the
     pre-LPF parameter is how a device WITHOUT one reaches this quantity,
     so it does not get to overwrite a filter the record already fixed. */
  if (rv->character.input_in <= 0.0f &&
      reverb_pre_lpf(preLpf > 7 ? 7 : preLpf, &fb, &in)) {
    rv->pre_fb = fb;
    rv->pre_in = in;
  }
  /* Level is recovered: the CPU forms 4*p, so the parameter is a linear
     level over 0..127 against a 512 full scale. */
  rv->level = (float)(4u * (unsigned)(level > 127 ? 127 : level)) / 512.0f;
  /* Below character 6, Time IS the decay and the decay is a chip register
     (`P-0359`). The firmware forms `min(380, floor(p * 380 / 108))` and
     writes it to XP 0x337a / 0x336e / 0x337e depending on which program
     layout is loaded - a 9-bit control register in the 0x3364..337e bank,
     not coefficient memory - and that bank's full scale is 512, the same
     scale the Level register runs on. The tank's per-pass loop gain is
     therefore `register / 512`, linear, 0 to 0.7422, with nothing fitted.
     Two separately compiled firmwares for this part agree on the top of
     that range: the JV-1080 reaches the same quantity through a coefficient
     instead, `48 * v / 8192`, and caps it at 0.7441.
     It is applied ONCE PER TANK HALF. That is how the JV holds the same
     quantity - not as a register but as a coefficient, in two slots, one
     inside each half of its own tank - and it is where this program has
     room for it: the only two coefficients in the whole reverb block that
     nothing else explains are the unities at CRAM 68 and 84, one per half.
     So the round trip through both halves carries the register twice, and
     the T60 that falls out is a fact about the character's own line
     lengths and not a number chosen here.
     From character 6 up the firmware does something else entirely with
     Time - it patches delay addresses, and the register carries Feedback,
     which this engine does not plumb - so those characters keep the decay
     measured off the demo songs' own endings (`M-013`). */
  {
    unsigned index = rv->character_index < 10u ? rv->character_index : 4u;
    unsigned p = time > 127 ? 127u : (unsigned)time;
    unsigned samples[2];
    for (unsigned h = 0; h < 2; ++h) {
      samples[h] = 0u;
      for (unsigned i = 0; i < XP_REVERB_HALF_BUFFERS; ++i) {
        unsigned b = XP_REVERB_HALF_BUFFERS * (h + 1u) + i;
        samples[h] += rv->far[b] - rv->head[b];
      }
    }
    double seconds = rv->output_rate > 0.0
      ? (double)(samples[0] + samples[1]) / rv->output_rate : 0.0;
    if (index < 6u) {
      unsigned reg = p * 380u / 108u;
      double g = (double)(reg > 380u ? 380u : reg) / 512.0;
      if (g < 0.001)
        g = 0.001;
      for (unsigned h = 0; h < 2; ++h)
        rv->decay[h] = (float)g;
      /* the decay the register and the lines come to, for reporting */
      rv->target_t60 = 3.0 * seconds / (2.0 * std::log10(1.0 / g));
    } else {
      rv->target_t60 = 0.1423 * std::exp(0.0292 * (double)p);
      for (unsigned h = 0; h < 2; ++h) {
        double half = rv->output_rate > 0.0
          ? (double)samples[h] / rv->output_rate : 0.0;
        double g = 0.0;
        if (half > 0.0 && rv->target_t60 > 0.01)
          g = std::pow(10.0, -3.0 * half / rv->target_t60);
        if (g > 0.995)
          g = 0.995;
        else if (g < 0.05)
          g = 0.05;
        rv->decay[h] = (float)g;
      }
    }
  }
  /* How fast the tail darkens: the pole of each half's own one-pole, which
     the ROM puts one per half and not one per line. The pole is the pair's
     POSITIVE word (`P-0360`). Program order cannot say which word is which,
     because the two multiplies land in one accumulator and commute - and
     the character record proves the compiler used that freedom, writing the
     pair to CRAM (59, 58) for half 1 and (74, 75) for half 2, the two
     orders opposed. Four things fix the role on the sign instead. The chip's
     other one-pole in this same block settles the form: the pre-LPF pair is
     `(pole, input)` with both words positive and `p = 0` giving (0, 1), an
     exact bypass, so the recurrence adds `coefficient * y'` with the
     coefficient as stored and a positive word is a lowpass pole. A negative
     word in that place would be a treble-lifting pole, which is not what a
     damping filter in a feedback loop is. Read this way the DC gain
     `input / (1 - pole)` is -0.5417, -0.5536 and -0.5455 over the three
     distinct pairs - a design constant held inside 2 % while the pole moves
     by a factor of four - where the other assignment spreads it over 2.8x.
     And it puts the poles where a reverb designer would: 0.484375 on Room 3,
     Hall 1 and Hall 2, 0.25 and 0.125 on the Rooms' and Plate's first
     halves, so the halls damp hardest and the plate least.
     The DC gain is NOT applied here and the one-pole is normalised to unity
     at DC. It cannot be an uncompensated per-pass loss: with it in the loop
     the decay register's own full scale caps Hall 2 at a 1.65 s T60
     (measured, at Time 127), and the hardware needs more than that - 2.59 s
     on the demo song at Time 100 and about 2 s on the single-note reference.
     Where the chip restores it is in the accumulator and register file,
     which are not recovered. */
  rv->damp[0] = rv->character.damp_input[0];
  rv->damp[1] = rv->character.damp_input[1];
  /* The character's own return trim, the record's 53rd word, read against
     the 512 full scale the reverb's register bank runs on (`M-175`). Room
     1/2/3, Hall 2 and Plate carry 32 and Hall 1 carries 64, so this factor
     is exactly 1 on five of the six reverb characters and exactly 2 on
     Hall 1 - and on Delay and Panning Delay, which carry 64 as well.
     The 16 is the ROM's, not a reference chosen here to leave the other
     characters where they are: the output tap chain ends on CRAM 0xe000 =
     -16.0 at PRAM 153 of the single-module image, and 32/512 * 16 is 1.0
     exactly. What the engine does not have is the accumulator scaling
     between the two, so the absolute level still rests on the tap
     normalisation below; the ratio between characters does not. */
  rv->trim = (float)rv->character.return_trim * 16.0f / 512.0f;
  /* Normalised by the square root of the number of taps summed, which is
     the form `M-018` settled: the taps are mutually decorrelated, so their
     sum grows as the root of the count and not as the count, and the root
     of the total rather than of each side's is what measures right against
     the hardware recording of demo song 1. */
  rv->wet_gain_left = rv->level * rv->trim / std::sqrt((float)XP_REVERB_TAPS);
  rv->wet_gain_right = rv->wet_gain_left;
}

void reverb_process(struct xp_reverb *rv, const float *send, float *stereo,
                     size_t frames)
{
  if (!rv || !rv->active || !send || !stereo || !rv->eram)
    return;
  rv->rest.resting = false;

  /* Everything the frame loop reads is copied out first. The delay memory
     is written through a float pointer, which the compiler has to assume
     may point at any float in `*rv`, so reading the coefficients and the
     filter state through `rv` would reload each of them after every
     write. */
  float *const eram = rv->eram;
  const unsigned eramLen = rv->eram_len;
  const float allpassG = rv->allpass_g;
  const float preIn = rv->pre_in, preFb = rv->pre_fb;
  const float decay[2] = { rv->decay[0], rv->decay[1] };
  const float damp[2] = { rv->damp[0], rv->damp[1] };
  const float dampIn[2] = { 1.0f - rv->damp[0], 1.0f - rv->damp[1] };
  const float wetGainLeft = rv->wet_gain_left;
  const float wetGainRight = rv->wet_gain_right;
  float tapGain[XP_REVERB_TAPS];
  bool allpass[XP_REVERB_BUFFERS];
  for (unsigned i = 0; i < XP_REVERB_TAPS; ++i)
    tapGain[i] = rv->tap_gain[i];
  for (unsigned i = 0; i < XP_REVERB_BUFFERS; ++i)
    allpass[i] = rv->character.allpass[i];
  float preState = rv->pre_state;
  float dampState[2] = { rv->damp_state[0], rv->damp_state[1] };
  float tankReturn = rv->tank_return;
  float *const preDelay = rv->pre_delay_taps ? rv->pre_delay_buf : nullptr;
  const size_t preDelayLen = rv->pre_delay_len;
  const size_t preDelayTaps = rv->pre_delay_taps;
  size_t preDelayPos = rv->pre_delay_pos;
  unsigned pos = rv->eram_pos;

  size_t done = 0;
  while (done < frames) {
    /* The delay memory's base pointer steps back one sample per sample and
       address A is read at base + A, wrapped. Each address wraps once per
       turn of the memory, so the frames are taken in runs across which no
       address does: within a run every access is the run's own base plus a
       fixed offset, A or A - eramLen, and the loop below has no wrap in
       it. A run ends where the base pointer or the first address reaches
       the end of the memory. */
    ptrdiff_t farAt[XP_REVERB_BUFFERS], headAt[XP_REVERB_BUFFERS];
    ptrdiff_t tapAt[XP_REVERB_TAPS];
    size_t run = (size_t)pos + 1u;
    const auto place = [&](unsigned address) -> ptrdiff_t {
      if (pos + address < eramLen)
        return (ptrdiff_t)address;
      const size_t left = (size_t)(pos + address - eramLen) + 1u;
      if (left < run)
        run = left;
      return (ptrdiff_t)address - (ptrdiff_t)eramLen;
    };
    for (unsigned i = 0; i < XP_REVERB_BUFFERS; ++i) {
      farAt[i] = place(rv->far[i]);
      headAt[i] = place(rv->head[i]);
    }
    for (unsigned i = 0; i < XP_REVERB_TAPS; ++i)
      tapAt[i] = place(rv->tap[i]);
    if (run > frames - done)
      run = frames - done;

    /* One buffer as the program runs it: the far end is already read, and
       the section is an allpass where the character enables its pair and
       a plain delay where it does not. */
    const auto section = [&](float *base, unsigned b, float x,
                             float delayed) -> float {
      if (allpass[b]) {
        float v = x + allpassG * delayed;
        base[headAt[b]] = v;
        return delayed - allpassG * v;
      }
      base[headAt[b]] = x;
      return delayed;
    };

    float *base = eram + pos;
    for (size_t k = done; k < done + run; ++k, --base) {
      float x = send[k];
      float wetL = 0.0f, wetR = 0.0f;
      float tail[2], r[XP_REVERB_BUFFERS];
      if (preDelay) {
        const size_t read = preDelayPos >= preDelayTaps
          ? preDelayPos - preDelayTaps
          : preDelayPos + preDelayLen - preDelayTaps;
        preDelay[preDelayPos] = x;
        x = preDelay[read];
        if (++preDelayPos >= preDelayLen)
          preDelayPos = 0;
      }
      /* the pre-LPF one-pole, on the way in */
      preState = preIn * x + preFb * preState;
      x = preState;
      /* The instructions run in PRAM index order, and every far end is
         read before the writes of its own group, so read them all first. */
      for (unsigned i = 0; i < XP_REVERB_BUFFERS; ++i)
        r[i] = base[farAt[i]];
      /* instructions 41..57: the four series allpasses of the input
         diffuser */
      for (unsigned i = 0; i < 4; ++i)
        x = section(base, i, x, r[i]);
      /* Instruction 55 reads half 1's last delay before half 1's own
         writes, and instruction 73 reads half 2's last delay before half
         2's - the two feedback returns. WHICH ACCUMULATOR EACH RETURN
         REACHES IS NOT RECOVERED (`M-173`): the ROM fixes the graph and
         the order, not the routing of the multiplies. This is the
         figure-of-eight the two-half shape is named for - half 1 takes the
         input and half 2's return, half 2 takes half 1's. Half 2's return
         is read after half 1's writes in program order, so it arrives one
         sample later, which is what a pipelined read-before-write does
         with it. */
      tail[0] = r[7];
      tail[1] = r[11];
      for (unsigned i = 0; i < 2; ++i) {
        float back = i == 0 ? tankReturn : tail[0];
        unsigned b = XP_REVERB_HALF_BUFFERS * (i + 1u);
        back *= decay[i];
        /* the half's own damping one-pole, normalised to unity at DC */
        dampState[i] = back * dampIn[i] + dampState[i] * damp[i];
        back = dampState[i];
        if (i == 0)
          back += x;
        float y = section(base, b, back, r[b]);          /* allpass */
        y = section(base, b + 1u, y, r[b + 1u]);          /* delay */
        y = section(base, b + 2u, y, r[b + 2u]);          /* allpass */
        (void)section(base, b + 3u, y, r[b + 3u]);        /* delay */
      }
      tankReturn = tail[1];
      /* Instructions 89..103: the eight output taps, read after the
         writes, at the addresses the character carries and with the gains
         the program's own coefficient RAM carries. Four to a side is the
         only split the program order offers - the record interleaves the
         taps in two groups of four, one from each pair of slots - and like
         the returns above it is routing, which is not recovered. */
      for (unsigned i = 0; i < XP_REVERB_TAPS; ++i) {
        float v = tapGain[i] * base[tapAt[i]];
        if (i < XP_REVERB_TAPS / 2u)
          wetL += v;
        else
          wetR += v;
      }
      stereo[k * 2] += wetL * wetGainLeft;
      stereo[k * 2 + 1] += wetR * wetGainRight;
    }
    done += run;
    pos = run > pos ? eramLen - 1u : pos - (unsigned)run;
  }

  rv->eram_pos = pos;
  rv->pre_delay_pos = preDelayPos;
  rv->pre_state = preState;
  rv->damp_state[0] = dampState[0];
  rv->damp_state[1] = dampState[1];
  rv->tank_return = tankReturn;
}

bool reverb_idle(struct xp_reverb *rv, const float *send, size_t frames)
{
  if (!rv || !rv->active || !send || !rv->eram)
    return false;
  if (!rest_through(&rv->rest, send, frames, rv->eram_len,
                    [rv] { return stateIsZero(rv); }))
    return false;
  rv->eram_pos = (unsigned)ring_back(rv->eram_pos, frames, rv->eram_len);
  if (rv->pre_delay_buf && rv->pre_delay_taps)
    rv->pre_delay_pos =
      ring_forward(rv->pre_delay_pos, frames, rv->pre_delay_len);
  return true;
}

}}  // namespace EmuSC::Xp
