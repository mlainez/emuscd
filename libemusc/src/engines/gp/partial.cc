/*  
 *  This file is part of libEmuSC, a Sound Canvas emulator library
 *  Copyright (C) 2022-2026  Håkon Skjelten
 *
 *  libEmuSC is free software: you can redistribute it and/or modify it
 *  under the terms of the GNU Lesser General Public License as published
 *  by the Free Software Foundation, either version 2.1 of the License, or
 *  (at your option) any later version.
 *
 *  libEmuSC is distributed in the hope that it will be useful, but
 *  WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with libEmuSC. If not, see <http://www.gnu.org/licenses/>.
 */

// Pitch corrections that must be calculated for each partial
// Static corrections:
//  - Key difference between rootkey and actual key (drum is similar) [semitone]
//  - Sample pitch correction as stored with sample control data [?]
//  - Scale tuning (seems to affect drums also in some unkown manner) [cent]
//  - Master key shift (not for drums) [semitone]
//  - Part key shift (on drums only for SC-55mk2+) [semitone]
//  - Master Coarse Tuning (RPN #2) [semitone]
//  - PitchKeyFollow from partial definition
// Dynamic corrections:
//  - Master tune (SysEx) [cent]
//  - Master fine tuning (RPN #1) [cent]
//  - Fine tune offset [Hz]
//  - Pitch bend

// Some radnom notes:
// - All coarse tune variables are in semitones. They are all added to the key
//   to find the correct rootkey. They are also only calculated once and do not
//   change over the time of a partial.
// - No key shifts affects drum parts on SC-55 (SC-55 OM page 17 & 24), but
//   part key shift affects drum parts on SC-55mk2+ (SC-55mkII OM page 21)
// - Pitch corrections in this class should perhaps be moved to the TVP class


#include "partial.h"
#include "ctrl_matrix.h"

#include <cstdio>
#include <cmath>


namespace EmuSC { namespace Gp {


Partial::Partial(int partialId, uint8_t key, uint8_t velocity,
		 uint16_t instrumentIndex, ControlRom &ctrlRom, WaveRom &waveRom,
		 WaveGenerator *LFO1, Settings *settings, int8_t partId,
		 int startDelay)
  : _instPartial(ctrlRom.instrument(instrumentIndex).partials[partialId]),
    _settings(settings),
    _partId(partId),
    _sampleRunComplete(false),
    _startDelay((startDelay < 0) ? 0 : ((startDelay > 255) ? 255 : startDelay)),
    _delayDrained(false),
    _toneDelay(2 * ctrlRom.instrument(instrumentIndex)
                     .partials[partialId].JVToneDelay),
    _toneWait(ctrlRom.instrument(instrumentIndex)
                .partials[partialId].JVDelayKeyOff
              ? -1
              : 2 * ctrlRom.instrument(instrumentIndex)
                      .partials[partialId].JVToneDelay),
    _toneGate(0),
    _toneGateVel(64),
    _toneDelayMode(ctrlRom.instrument(instrumentIndex)
                     .partials[partialId].JVToneDelayMode),
    _toneCancelled(false),
    _damping(false),
    _dampComplete(false),
    _dampGain(1),
    _dampFactor(1),
    _LFO2(NULL),
    _pitch(NULL),
    _tvf(NULL),
    _tva(NULL),
    _pitchAdj(0)
{
  _delayL.fill(0.0f);
  _delayR.fill(0.0f);
  _delayS.fill(0.0f);

  _drumSet = settings->get_param(PatchParam::UseForRhythm, partId);
  if (_drumSet)
    _drumRxNoteOff = _settings->get_param(DrumParam::RxNoteOff, _drumSet-1,key);

  // The JV's LFOs are per tone, both of them, and run the JV law (scdb D-37).
  // Everything else keeps the Note's shared LFO1 and a Sound Canvas LFO2.
  if (_instPartial.hasJVLfo && ctrlRom.lookupTables.hasJVLfo) {
    _LFO1own = new WaveGenerator(_instPartial, ctrlRom.lookupTables, settings,
                                 partId, 0);
    _LFO2 = new WaveGenerator(_instPartial, ctrlRom.lookupTables, settings,
                              partId, 1);
    LFO1 = _LFO1own;
  } else {
    _LFO2 = new WaveGenerator(_instPartial, ctrlRom.lookupTables,settings,partId);
  }

  // The controller matrix is built here and read there, so every consumer is
  // handed the array rather than recomputing it (scdb D-79).
  _jvCtrlMatrix = _instPartial.hasJVCtrlMatrix &&
                  settings->device()->ctrlJv.enabled;
  if (_jvCtrlMatrix) {
    _update_jv_ctrl_matrix();
    if (_LFO1own)
      _LFO1own->set_jv_rate_offset(_jvCtrlAcc[(int) JvCtrlDest::Lfo1Rate] >> 8);
    if (_LFO2)
      _LFO2->set_jv_rate_offset(_jvCtrlAcc[(int) JvCtrlDest::Lfo2Rate] >> 8);
  }

  _pitch = new Pitch(ctrlRom, instrumentIndex, partialId, key, velocity, LFO1,
                     _LFO2, settings, partId,
                     _jvCtrlMatrix ? _jvCtrlAcc : nullptr);

  _tvf = new TVF(_instPartial, key, velocity, LFO1, _LFO2,
                 ctrlRom.lookupTables, settings, partId,
                 _jvCtrlMatrix ? _jvCtrlAcc : nullptr);

  int sampleIndex = _pitch->get_sample_id();
  _tva = new TVA(ctrlRom, key, velocity, sampleIndex, LFO1, _LFO2, settings,
                 partId, instrumentIndex, partialId,
                 _jvCtrlMatrix ? _jvCtrlAcc : nullptr);

  _ctrlSample = &ctrlRom.sample(sampleIndex);
  _pcmSamples = &waveRom.samples(sampleIndex).samplesF;
  _waveOscillator = new WaveOscillator(_ctrlSample, _pcmSamples,
                                       std::bind(&Partial::first_run_cb, this));

  // FIXME: A few sample definitions in the SC-55 ROM have loop length >
  // sample length. This makes EmuSC crash as it loops outside range. The
  // following hack prevents a crash, but audio is wrong for these samples.
  // TODO: Figure out why this works on the real hardware.
  // Example: Concert Cym. (Con_sym), #59 of Orchestra drumkit
  if (_ctrlSample->loopLen > _ctrlSample->sampleLen) {
    std::fprintf(stderr, "libEmuSC: Internal error, loop length > sample length!\n"
                 " => loop length = sample length\n");
    _ctrlSample->loopLen = _ctrlSample->sampleLen;
  }
}


Partial::~Partial()
{
  delete _pitch;
  delete _tvf;
  delete _tva;

  delete _waveOscillator;

  delete _LFO2;
  delete _LFO1own;
}


bool Partial::get_sample_set(std::array<std::array<float, 256>, 2> &dryBus,
			     std::array<float, 256> &sendBus)
{
  // The Tone Delay's two counters, both in control periods (scdb D-78). The
  // queued note off runs whether or not the voice has started sounding: with a
  // NORMAL delay the machine postpones the whole gate, so a key held for 0.8 s
  // under a 1.02 s delay still sounds for 0.8 s, an second later.
  if (_toneGate > 0 && --_toneGate == 0)
    _release_now(_toneGateVel);

  if (_toneCancelled) {                  // HOLD, released inside the delay
    sendBus.fill(0.0f);
    return 1;
  }

  if (_toneWait != 0) {
    sendBus.fill(0.0f);
    if (_damping)                        // its voice was taken while it waited
      return 1;
    if (_toneWait > 0)
      _toneWait--;
    return 0;
  }

  const bool finished = (_tva->finished() || _dampComplete);

  // A finished voice generates nothing, but one that started inside a control
  // period still owes the samples its start delay pushed past the end of the
  // last period. Emit those once, then report the voice as done.
  if (finished && (_startDelay == 0 || _delayDrained)) {
    sendBus.fill(0.0f);
    return 1;
  }

  // Left uninitialised: on the sounding path below, the oscillator writes
  // every element of partialBuf[0], the TVF rewrites it in place, and the TVA
  // assigns all 256 elements of each of the three blocks from it. The drain
  // path is the one that needs them silent, and clears them itself.
  // A voice with no start delay has its send written straight into sendBus.
  std::array<std::array<float, 256>, 2> partialBuf;
  std::array<float, 256> heldSend;
  std::array<float, 256> &partialSend = (_startDelay == 0) ? sendBus : heldSend;

  if (finished) {
    // Silence, because what this period owes is the tail the start delay
    // held over from the last one and nothing behind it.
    partialBuf[0].fill(0.0f);
    partialBuf[1].fill(0.0f);
    partialSend.fill(0.0f);
    _delayDrained = true;
  } else {
    // A JV rhythm note bends by its own Pitch Bend Range, not the part's.
    const float pitchBend = _instPartial.hasJVBendRange
      ? _settings->get_pitchBend_factor(_partId, _instPartial.JVBendRange)
      : _settings->get_pitchBend_factor(_partId);
    _waveOscillator->get_sample_set(_pitch, pitchBend, partialBuf[0]);

    _tvf->apply_sample_set(partialBuf[0]);
    _tva->apply_sample_set(partialBuf, partialSend);

    // The oscillator reports the end of a non-looping sample while it is still
    // filling the current control block. Terminating the TVA from inside that
    // report sets the envelope and dynamic levels to zero before the block is
    // amplified, so the samples the oscillator had already produced are
    // multiplied by zero and lost. Samples shorter than one control block are
    // lost in their entirety, which is why "Square Click" and the other short
    // one-shot percussion sounds rendered as digital silence (PROVENANCE.md
    // P-0039). Terminate the voice only once the block has been amplified.
    if (_sampleRunComplete) {
      _sampleRunComplete = false;
      _tva->set_phase(Envelope::Phase::Terminated);
    }

    // A partial whose voice was taken by another note is faded out rather than
    // cut off; the fade is a fixed rate per model and is independent of the
    // tone's own release (PROVENANCE.md P-0080).
    if (_damping) {
      for (int i = 0; i < 256; i++) {
        partialBuf[0][i] *= _dampGain;
        partialBuf[1][i] *= _dampGain;
        partialSend[i]   *= _dampGain;
        _dampGain *= _dampFactor;
      }

      if (_dampGain < 1e-4)              // -80 dB, below a 16 bit sample step
        _dampComplete = true;
    }
  }

  if (_startDelay == 0) {
    for (int i = 0; i < 256; i++) {
      dryBus[0][i] += partialBuf[0][i];
      dryBus[1][i] += partialBuf[1][i];
    }

    return 0;
  }

  // The voice started _startDelay samples into some control period, so what
  // it plays in this one is the tail held over from the last period followed
  // by the head of what it has just generated; the rest is held over again.
  const int d = _startDelay;

  for (int i = 0; i < d; i++) {
    dryBus[0][i] += _delayL[i];
    dryBus[1][i] += _delayR[i];
    sendBus[i]    = _delayS[i];
  }
  for (int i = d; i < 256; i++) {
    dryBus[0][i] += partialBuf[0][i - d];
    dryBus[1][i] += partialBuf[1][i - d];
    sendBus[i]    = partialSend[i - d];
  }
  for (int i = 0; i < d; i++) {
    _delayL[i] = partialBuf[0][256 - d + i];
    _delayR[i] = partialBuf[1][256 - d + i];
    _delayS[i] = partialSend[256 - d + i];
  }

  return _delayDrained ? 1 : 0;
}


void Partial::_release_now(uint8_t releaseVelocity)
{
  // Ignore note off for uninterruptible drums (set by drum set flag)
  if (!(_drumSet && !_drumRxNoteOff)) {
    _released = true;
    if (_pitch) _pitch->note_off();
    if (_tvf) _tvf->note_off(releaseVelocity);
    if (_tva) _tva->note_off(releaseVelocity);
    if (_LFO1own) _LFO1own->note_off();
    if (_LFO2) _LFO2->note_off();
  }
}


// A tone with no delay releases here and now, which is every Sound Canvas
// partial, every rhythm note and 505 of the JV's 539 enabled factory tones.
// The other three paths are the JV's Tone Delay (scdb D-78), measured on the
// reference: a KEY-OFF tone is STARTED by the note off and releases one
// control period later; a HOLD tone released before its delay expires never
// sounds at all, and after it releases at once; a NORMAL tone's note off is
// postponed by the delay, exactly as its note on was.
void Partial::stop(uint8_t releaseVelocity)
{
  if (_toneWait < 0) {                   // KEY-OFF: the note off starts it
    _toneWait = 0;
    _toneGate = 1;
    _toneGateVel = releaseVelocity;
    return;
  }

  if (_toneDelay == 0 || _toneDelayMode == 1) {
    if (_toneWait > 0) {                 // HOLD, and the key came up first
      _toneCancelled = true;
      _released = true;
      return;
    }
    _release_now(releaseVelocity);
    return;
  }

  if (_toneGate <= 0) {
    _toneGate = _toneDelay;
    _toneGateVel = releaseVelocity;
  }
}


// Give up this partial's voice: fade it out at a fixed rate and terminate it.
// Unlike a note off this is not the tone's release; the rate is a property of
// the synth, measured on both models (PROVENANCE.md P-0080).
void Partial::damp(float dBPerMillisecond)
{
  if (_damping)
    return;

  // The fade steps once per sample of the voice loop, which runs at libEmuSC's
  // fixed 32 kHz internal rate (resampler.h), not at the host's output rate.
  const float internalRate = 32000.0;

  float dBPerSample = dBPerMillisecond * 1000.0 / internalRate;
  _dampFactor = std::pow(10.0, -dBPerSample / 20.0);
  _dampGain = 1;
  _damping = true;
}


// Update parameters every 256th sample @32k
// The three controller values, in the firmware's own order - modulation
// (@0x6136), aftertouch (@0x6106), expression (@0x6156) - into the twelve
// destination accumulators. Rebuilt every control period, which is what the
// machine does when a controller moves: measured on the reference, a note
// already sounding follows the wheel, including the LFO RATE destination that
// has no per-voice updater of its own.
void Partial::_update_jv_ctrl_matrix(void)
{
  const CtrlMatrixJvLaw &law = _settings->device()->ctrlJv;
  const int ctrl[3] = {
    _settings->get_param(PatchParam::Modulation, _partId) & 0x7f,
    _settings->get_param(PatchParam::ChannelPressure, _partId) & 0x7f,
    _settings->get_param(PatchParam::Expression, _partId) & 0x7f
  };
  jv_ctrl_accumulate(law, _instPartial.JVCtrlDest, _instPartial.JVCtrlSense,
                     ctrl, _jvCtrlAcc);
}


void Partial::update(void)
{
  if (_toneWait != 0 || _toneCancelled)  // the tone's delay has not run out
    return;

  // Before every consumer, and before the LFOs, whose RATE this can move.
  if (_jvCtrlMatrix) {
    _update_jv_ctrl_matrix();
    if (_LFO1own)
      _LFO1own->set_jv_rate_offset(_jvCtrlAcc[(int) JvCtrlDest::Lfo1Rate] >> 8);
    if (_LFO2)
      _LFO2->set_jv_rate_offset(_jvCtrlAcc[(int) JvCtrlDest::Lfo2Rate] >> 8);
  }

  if (_LFO1own) _LFO1own->update();     // before its consumers, as LFO2 below is not (unchanged order for the SC-55)
  if (_pitch) _pitch->update();
  if (_tvf) _tvf->update();
  if (_tva) _tva->update();

  if (_LFO2) _LFO2->update();
}


void Partial::first_run_cb(void)
{
  // Looping samples have their pitch tuned after the first loop point
  // Non-looping samples shall be terminated (if not complete already)
  if (_ctrlSample->loopMode != 2)
    _pitch->first_sample_run_complete();
  else
    _sampleRunComplete = true;
}

}}  // namespace EmuSC::Gp
