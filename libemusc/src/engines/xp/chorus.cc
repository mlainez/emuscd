/* SPDX-License-Identifier: CC0-1.0 */
#include "chorus.h"
#include "reverb.h"

#include "common/constants.h"
#include "common/float_convert.h"
#include "devices/sc88.h"

#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace EmuSC { namespace Xp {

namespace {

/* The XP coefficient law: a sign-extended 14-bit mantissa, thirteen bits
   fractional, scaled by the two-bit exponent bits 15:14 carry
   (kXpCoefficientShift, common/constants.h;
   `08_effects/xp_coefficients.md`).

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

/* The whole part of a position in the line: never negative, far below
   2^31. Where doubles are x87's, the conversion C spells as a cast
   switches the FPU's rounding mode to truncate and back, twice a frame
   here. Rounding to nearest in the mode the FPU is already in, then
   stepping down when that landed above the value, is the same integer. */
size_t wholePart(double position)
{
#if defined(__i386__) && !defined(__SSE2__)
  long whole = std::lrint(position);
  if ((double)whole > position)
    --whole;
  return (size_t)whole;
#else
  return (size_t)position;
#endif
}

float tap(const struct xp_chorus *ch, double back)
{
  if (back < 1.0)
    back = 1.0;
  if (back > (double)(ch->len - 2u))
    back = (double)(ch->len - 2u);
  double read = (double)ch->pos - back;
  while (read < 0.0)
    read += (double)ch->len;
  size_t i0 = wholePart(read);
  double frac = read - (double)i0;
  size_t i1 = i0 + 1u >= ch->len ? 0u : i0 + 1u;
  return (float)((1.0 - frac) * ch->buf[i0] + frac * ch->buf[i1]);
}

/* Every value the chorus carries from one frame to the next, the sweep's
   phase aside: that is a position. */
bool stateIsZero(const struct xp_chorus *ch)
{
  return ch->pre_state == 0.0f && ch->fb_state_l == 0.0f &&
    ch->fb_state_r == 0.0f && ch->fb_hp_x1 == 0.0 && ch->fb_hp_y1 == 0.0 &&
    all_zero(ch->buf, ch->len);
}

}  // namespace

bool chorus_init(struct xp_chorus *ch, double outputRate,
                  const struct XpDeviceProfile *profile)
{
  if (!ch || outputRate < 8000.0 || outputRate > 192000.0)
    return false;
  if (!profile)
    profile = &SC88_PROFILE;
  std::memset(ch, 0, sizeof *ch);
  ch->len = (size_t)(profile->chorusMaxMs * outputRate / 1000.0) + 4u;
  ch->buf = (float *)std::calloc(ch->len, sizeof *ch->buf);
  if (!ch->buf)
    return false;
  ch->output_rate = outputRate;
  ch->rest.quiet_frames = ch->len;
  ch->pre_in = 1.0f;
  ch->modulator = profile->chorusModulator;
  ch->feedback_tap = profile->chorusFeedbackTap;
  if (profile->chorusLoopHighpassHz > 0.0) {
    ch->fb_hp_on = true;
    ch->fb_hp_coefficient = std::exp(-2.0 * 3.14159265358979323846 *
                                     profile->chorusLoopHighpassHz /
                                     outputRate);
  }
  /* GS's own defaults: level 0x40, feedback 0x08, delay 0x50, rate 0x03,
     depth 0x13, pre-LPF 0 (`04_protocol/sysex.md`). */
  chorus_set_params(nullptr, ch, 0x40, 0x08, 0x50, 0x03, 0x13, 0);
  ch->active = true;
  return true;
}

void chorus_destroy(struct xp_chorus *ch)
{
  if (!ch)
    return;
  std::free(ch->buf);
  std::memset(ch, 0, sizeof *ch);
}

void chorus_reset(struct xp_chorus *ch)
{
  if (!ch || !ch->buf)
    return;
  std::memset(ch->buf, 0, ch->len * sizeof *ch->buf);
  ch->pos = 0;
  /* Phase 0 at reset is a choice, not a reading. The JV-1080's chorus LFO
     runs freely from power-on: two captures of one stimulus taken 349.75 s
     apart read phases 0.3451 cycles apart against the 0.3445 the rate
     predicts, so nothing the stimulus sends resets it (`P-xxxx`). The phase
     a song starts at is therefore set by how long the unit has been on. */
  ch->phase = 0.0;
  ch->pre_state = 0.0f;
  ch->fb_state_l = 0.0f;
  ch->fb_state_r = 0.0f;
  ch->fb_hp_x1 = 0.0;
  ch->fb_hp_y1 = 0.0;
  ch->rest.resting = false;
  ch->rest.quiet_frames = ch->len;
}

bool chorus_macro(const struct xp_rom *rom, uint8_t macro, uint8_t out[8])
{
  if (!rom || !rom->bytes || !out || macro > 7)
    return false;
  uint32_t base = xp_profile(rom)->chorusMacroTable + (uint32_t)macro * 8u;
  if (base + 8u > rom->size)
    return false;
  for (unsigned i = 0; i < 8; ++i)
    out[i] = rom->bytes[base + i];
  return true;
}

void chorus_set_runtime(struct xp_chorus *ch, double delaySamples,
                         double depthSamples, double phaseStep,
                         float feedback, float level)
{
  if (!ch)
    return;
  ch->delay_samples = delaySamples;
  ch->depth_samples = depthSamples;
  ch->phase_step = phaseStep;
  ch->feedback = feedback;
  ch->level = level;
  /* The line has to hold the far end of the sweep. */
  double reach = delaySamples + depthSamples + 2.0;
  if (reach > (double)ch->len - 2.0)
    ch->depth_samples = (double)ch->len - 2.0 - delaySamples - 2.0;
  if (ch->depth_samples < 0.0)
    ch->depth_samples = 0.0;
}

void chorus_set_params(const struct xp_rom *rom, struct xp_chorus *ch,
                        uint8_t level, uint8_t feedback, uint8_t delay,
                        uint8_t rate, uint8_t depth, uint8_t preLpf)
{
  (void)rom;
  if (!ch)
    return;
  double scale = ch->output_rate / kXpNativeRate;

  float fb, in;
  if (reverb_pre_lpf(preLpf > 7 ? 7 : preLpf, &fb, &in)) {
    ch->pre_fb = fb;
    ch->pre_in = in;
  }
  /* Recovered exactly: `3*p` samples of delay memory. */
  ch->delay_samples = 3.0 * (double)(delay > 127 ? 127 : delay) * scale;
  /* Recovered exactly: `256*floor(p/4)` is an XP coefficient. */
  ch->feedback = (float)xp(
    (uint16_t)(256u * ((unsigned)(feedback > 127 ? 127 : feedback) / 4u)));
  /* Recovered exactly: `4*p` against a 512 full scale, as the reverb's. */
  ch->level = (float)(4u * (unsigned)(level > 127 ? 127 : level)) / 512.0f;
  /* Recovered exactly: `64*p` per control period on a 16-bit accumulator,
     which puts GS's default rate of 3 at 0.37 Hz and the top of the range
     at 15.5 Hz. */
  ch->phase_step = 64.0 * (double)(rate > 127 ? 127 : rate) / 65536.0 /
    kXpControlPeriodSeconds / ch->output_rate;

  /* The register the firmware forms is exact; its unit is not. Read as
     delay-memory samples it would sweep 25 ms at GS's default depth of
     0x13, which no chorus does, so a divisor is applied to bring the
     default to about 0.2 ms of sweep. The divisor is a **labelled choice**
     and the one number here that a decode of the DSP would replace. */
  unsigned registerDepth = (unsigned)((unsigned)(depth > 127 ? 127 : depth) *
                             5080u / 127u) + 40u;
  ch->depth_samples = (double)registerDepth / 128.0 * scale;
  if (ch->depth_samples > ch->delay_samples)
    ch->depth_samples = ch->delay_samples;
}

void chorus_process(struct xp_chorus *ch, const float *send, float *stereo,
                     size_t frames)
{
  if (!ch || !ch->active || !ch->buf || !send || !stereo)
    return;
  ch->rest.resting = false;
  for (size_t k = 0; k < frames; ++k) {
    /* The sweep, in the shape this device was measured to use. A sine runs
       -1..+1 about the nominal delay; a rising triangle runs 0..+1 above
       it, and its second tap takes the complement so the two stay in
       antiphase without either going below the nominal delay. */
    double sweep, other;
    if (ch->modulator == XP_CHORUS_MOD_TRIANGLE_UP) {
      sweep = ch->phase < 0.5 ? 2.0 * ch->phase : 2.0 * (1.0 - ch->phase);
      other = 1.0 - sweep;
    } else {
      sweep = std::sin(2.0 * 3.14159265358979323846 * ch->phase);
      other = -sweep;
    }
    float x = send[k];
    /* the pre-LPF one-pole, on the way in, as the reverb's is */
    ch->pre_state = ch->pre_in * x + ch->pre_fb * ch->pre_state;
    x = ch->pre_state;
    /* One line written once and read at two taps in antiphase. That the
       two sides are opposite ends of one sweep is the labelled part: the
       DSP's stereo phase is not decoded. */
    float left = tap(ch, ch->delay_samples + sweep * ch->depth_samples);
    float right = tap(ch, ch->delay_samples + other * ch->depth_samples);
    float back = ch->feedback_tap == XP_CHORUS_FB_TAP_LEFT
      ? left : 0.5f * (left + right);
    if (ch->fb_hp_on) {
      /* Scaled by (1+c)/2 so the gain is unity at the top of the band. The
         plain difference form peaks at 2/(1+c) there, which at feedback
         127 is a loop gain above one; hardware's static ring decays at
         the same rate from 1.6 to 16 kHz instead. */
      double y = 0.5 * (1.0 + ch->fb_hp_coefficient) *
          ((double)back - ch->fb_hp_x1) +
        ch->fb_hp_coefficient * ch->fb_hp_y1;
      ch->fb_hp_x1 = back;
      ch->fb_hp_y1 = y;
      back = (float)y;
    }
    ch->buf[ch->pos] = x + ch->feedback * back;
    if (++ch->pos >= ch->len)
      ch->pos = 0;
    ch->phase += ch->phase_step;
    if (ch->phase >= 1.0)
      ch->phase -= 1.0;
    stereo[k * 2] += ch->level * left;
    stereo[k * 2 + 1] += ch->level * right;
  }
}

bool chorus_idle(struct xp_chorus *ch, const float *send, size_t frames)
{
#if !XP_DOUBLE_ROUNDS_AS_DOUBLE
  /* Where doubles are evaluated wider than a double, how the phase rounds
     from frame to frame is whatever the compiler made of chorus_process()'s
     own loop, and a second loop here has no way to promise the same. The
     chorus is never idle in such a build. The phase stays in [0, 1), so
     XP_DOUBLE_ROUNDS_AS_DOUBLE's exponent-range proviso never applies. */
  (void)ch;
  (void)send;
  (void)frames;
  return false;
#else
  if (!ch || !ch->active || !ch->buf || !send)
    return false;
  if (!rest_through(&ch->rest, send, frames, ch->len,
                    [ch] { return stateIsZero(ch); }))
    return false;
  ch->pos = ring_forward(ch->pos, frames, ch->len);
  /* The phase is a running sum that rounds to a double at every step, so
     it has no closed form and is stepped frame by frame, as
     chorus_process() steps it. */
  double phase = ch->phase;
  const double step = ch->phase_step;
  for (size_t k = 0; k < frames; ++k) {
    phase += step;
    if (phase >= 1.0)
      phase -= 1.0;
  }
  ch->phase = phase;
  return true;
#endif
}

}}  // namespace EmuSC::Xp
