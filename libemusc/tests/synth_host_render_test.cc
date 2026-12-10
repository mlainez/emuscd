/* SPDX-License-Identifier: CC0-1.0 */

/* What a host may do to a Synth without changing a sample it renders.
 *
 * set_audio_format() may be called again on an XP-engine device: it then
 * renders what a Synth that was only ever given that format renders. The
 * second call reopens the engine after the wave ROM has released its raw
 * chips, so this is also the check that the engine can be rebuilt without
 * them. On the other devices a second call must leave a Synth that still
 * renders sound.
 *
 * get_next_frames() may be asked for any number of frames at a time: the
 * samples, and the count of clipped ones, are those get_next_frame() gives a
 * frame at a time.
 *
 * Each comparison is between two Synths in this process, so it needs a
 * device whose second instance renders what its first did. One that does not
 * is reported and left out.
 *
 * Run on every device whose ROMs are given; skipped when none is.
 *
 *   SC55_CONTROL_ROM,     SC55_CPU_ROM,     SC55_WAVE_ROMS
 *   SC55MKII_CONTROL_ROM, SC55MKII_CPU_ROM, SC55MKII_WAVE_ROMS
 *   JV880_CONTROL_ROM,                      JV880_WAVE_ROMS
 *   SC88_CONTROL_ROM,                       SC88_WAVE_ROMS
 *   JV1080_CONTROL_ROM,                     JV1080_WAVE_ROMS
 *
 * The wave ROMs are comma separated, in chip order.
 */

#include "synth.h"
#include "control_rom.h"
#include "wave_rom.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {

const uint32_t kRate = 44100;
const size_t kFrames = kRate * 2;
const size_t kBlock = 256;
/* Full-velocity notes struck together, the loudest passage of the render. */
const unsigned kLoudNotes = 24;

std::vector<std::string> split_commas(const std::string &s)
{
  std::vector<std::string> out;
  std::string::size_type start = 0;
  while (start <= s.size()) {
    std::string::size_type comma = s.find(',', start);
    if (comma == std::string::npos) {
      out.push_back(s.substr(start));
      break;
    }
    out.push_back(s.substr(start, comma - start));
    start = comma + 1;
  }
  return out;
}

struct Device {
  std::unique_ptr<EmuSC::ControlRom> ctrl;
  std::unique_ptr<EmuSC::WaveRom> wave;
  std::unique_ptr<EmuSC::Synth> synth;
};

/* Loads <PREFIX>_CONTROL_ROM, _CPU_ROM (if set) and _WAVE_ROMS; false when
   they are not given. */
bool load(const std::string &prefix, Device &d)
{
  const char *control = getenv((prefix + "_CONTROL_ROM").c_str());
  const char *cpu = getenv((prefix + "_CPU_ROM").c_str());
  const char *wave = getenv((prefix + "_WAVE_ROMS").c_str());
  if (!control || !wave)
    return false;
  try {
    d.ctrl.reset(new EmuSC::ControlRom(control, cpu ? cpu : ""));
    d.wave.reset(new EmuSC::WaveRom(split_commas(wave), *d.ctrl));
  } catch (const std::string &e) {
    std::cerr << prefix << " ROM load failed: " << e << std::endl;
    return false;
  }
  d.synth.reset(new EmuSC::Synth(*d.ctrl, *d.wave));
  return true;
}

/* A chord, a drum hit and a release, loud enough to be far from silence. */
void play(EmuSC::Synth &synth)
{
  synth.seed_random(1);
  synth.midi_input(0x90, 60, 110, 0);
  synth.midi_input(0x90, 64, 100, 0);
  synth.midi_input(0x99, 38, 120, 4000);
  synth.midi_input(0x90, 67, 127, 9000);
  synth.midi_input(0x80, 60, 0, kRate);
  for (unsigned n = 0; n < kLoudNotes; n++)
    synth.midi_input(0x90 + n % 4, 36 + n * 2, 127, kRate + kRate / 4);
}

std::vector<float> render_blocks(EmuSC::Synth &synth, size_t block = kBlock)
{
  std::vector<float> out(kFrames * 2);
  for (size_t f = 0; f < kFrames; f += block) {
    size_t n = kFrames - f < block ? kFrames - f : block;
    synth.get_next_frames(out.data() + f * 2, n);
  }
  return out;
}

std::vector<float> render_frames(EmuSC::Synth &synth)
{
  std::vector<float> out(kFrames * 2);
  for (size_t f = 0; f < kFrames; f++)
    synth.get_next_frame(out[f * 2], out[f * 2 + 1]);
  return out;
}

bool audible(const std::vector<float> &v)
{
  for (float s : v)
    if (s > 0.01f || s < -0.01f)
      return true;
  return false;
}

bool same(const std::vector<float> &a, const std::vector<float> &b)
{
  return a.size() == b.size() &&
         std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

bool check(const std::string &prefix)
{
  Device once, control, twice, framewise, uneven;
  if (!load(prefix, once) || !load(prefix, control) || !load(prefix, twice) ||
      !load(prefix, framewise) || !load(prefix, uneven))
    return false;

  once.synth->set_audio_format(kRate, 2);
  play(*once.synth);
  const std::vector<float> reference = render_blocks(*once.synth);
  assert(audible(reference));
  const uint32_t clipped = once.synth->get_num_clipped_samples();

  control.synth->set_audio_format(kRate, 2);
  play(*control.synth);
  if (!same(render_blocks(*control.synth), reference)) {
    std::cout << prefix << ": a second instance renders differently; "
              << "not compared" << std::endl;
    return true;
  }

  twice.synth->set_audio_format(32000, 2);
  twice.synth->set_audio_format(kRate, 2);
  play(*twice.synth);
  if (twice.ctrl->uses_xp_engine())
    assert(same(render_blocks(*twice.synth), reference));
  else
    assert(audible(render_blocks(*twice.synth)));

  framewise.synth->set_audio_format(kRate, 2);
  play(*framewise.synth);
  assert(same(render_frames(*framewise.synth), reference));
  assert(framewise.synth->get_num_clipped_samples() == clipped);

  uneven.synth->set_audio_format(kRate, 2);
  play(*uneven.synth);
  assert(same(render_blocks(*uneven.synth, 1000), reference));
  assert(uneven.synth->get_num_clipped_samples() == clipped);

  std::cout << prefix << ": ok, " << clipped << " clipped samples"
            << std::endl;
  return true;
}

}  // namespace

int main()
{
  unsigned checked = 0;
  for (const char *prefix : { "SC55", "SC55MKII", "JV880", "SC88", "JV1080" })
    checked += check(prefix) ? 1 : 0;
  if (!checked) {
    std::cerr << "no ROMs given; skipped" << std::endl;
    return 77;
  }
  return 0;
}
