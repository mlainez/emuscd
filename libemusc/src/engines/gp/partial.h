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


#ifndef __PARTIAL_H__
#define __PARTIAL_H__


#include "../../control_rom.h"
#include "pitch.h"
#include "wave_oscillator.h"
#include "../../settings.h"
#include "tva.h"
#include "tvf.h"
#include "wave_generator.h"
#include "../../wave_rom.h"

#include <array>
#include <cmath>
#include <stdint.h>


namespace EmuSC { namespace Gp {


class Partial
{
public:
  // startDelay is where inside the current control period the voice starts,
  // in samples [0, 256).  Everything about the voice - oscillator, envelopes
  // and LFOs - then runs on a timeline of its own that begins there, which is
  // what the SC-55mkII does (PROVENANCE.md P-0229).
  Partial(int partialId, uint8_t key, uint8_t velocity,
	  uint16_t instrumentIndex, ControlRom &controlRom, WaveRom &waveRom,
	  WaveGenerator *LFO1, Settings *settings, int8_t partId,
	  int startDelay = 0);
  ~Partial();

  // dryBus accumulates the panned stereo signal; sendBus is assigned the same
  // signal taken before the panner, for the effect sends (PROVENANCE.md
  // P-0182), and is silent on a call that generates nothing.
  bool get_sample_set(std::array<std::array<float, 256>, 2> &dryBus,
		      std::array<float, 256> &sendBus);

  void stop(uint8_t releaseVelocity = 64);

  // Whether the tone's own delay is still holding this voice silent.
  inline bool tone_delayed(void) const { return _toneWait != 0; }
  void damp(float dBPerMillisecond);
  void update(void);

  // Whether this partial's voice has been handed to another note
  inline bool is_damping(void) const { return _damping; }

  // Whether the note off has reached this partial's envelopes. A rhythm tone
  // that ignores note off never releases, and the JV-880's allocator orders
  // its voices by this (Synth::_steal_partial_jv), so it is kept per partial.
  inline bool released(void) const { return _released; }

  void first_run_cb(void);

  inline int get_current_lfo(void)
  { if (_LFO2) return _LFO2->value(); return 0; }
  int get_current_pitch(void)
  { if (_pitch) return _pitch->get_envelope_value(); return 0;}
  int get_current_tvf(void)
  { if (_tvf) return _tvf->get_envelope_value(); return 0;}
  int get_current_tva(void)
  { if (_tva) return _tva->get_envelope_value(); return 0;}

private:
  struct ControlRom::InstPartial &_instPartial;
  struct ControlRom::Sample *_ctrlSample;

  std::vector<float> *_pcmSamples;

  Settings *_settings;
  int8_t _partId;

  int _drumSet;           // 0 = Not a drumset, 1 & 2 is drumset 0 & 1
  bool _drumRxNoteOff;    // Static parameter (cannot change during a note)

  bool _sampleRunComplete; // Non-looping sample reached its end in this block

  // Sub-period start.  The voice generates its 256 samples per control period
  // exactly as a voice starting on the period boundary does; they are written
  // into the part's buffer _startDelay samples late, and the samples pushed
  // past the end of the period are held here for the next one.  That is the
  // same thing as giving the voice its own control-period phase, and it is
  // why the first period a voice ever plays is a partial one.
  const int _startDelay;
  bool _delayDrained;      // the held tail has been emitted; the voice is done

  // The JV's Tone Delay (scdb D-78), counted in whole control periods because
  // the machine's own delay counter is: it ticks twice per unit of the tone's
  // 0-127 Delay Time byte on the same 8 ms service pass the engine's control
  // period already is.  _toneWait > 0 is a voice still waiting, -1 a KEY-OFF
  // tone waiting for the note off that starts it, 0 a voice that sounds.
  // _toneGate is the note off that a NORMAL delay postpones by the same
  // amount, and by one period for a KEY-OFF tone.
  int      _toneDelay;                  // periods, 2 per unit; 0 = no delay
  int      _toneWait;
  int      _toneGate;                   // periods until a queued note off; <=0 none
  uint8_t  _toneGateVel;
  uint8_t  _toneDelayMode;              // 0 NORMAL, 1 HOLD, 2 PLAY-MATE
  bool     _toneCancelled;              // HOLD released before the delay ran out

  void _release_now(uint8_t releaseVelocity);

  // The per-tone controller matrix (scdb D-79). Twelve destination
  // accumulators, rebuilt from the part's three controller values once per
  // control period and read by Pitch, TVF, TVA and the two LFOs, each of which
  // holds a pointer to this array. All zero on a device without a matrix.
  int  _jvCtrlAcc[13] = {};
  bool _jvCtrlMatrix = false;
  void _update_jv_ctrl_matrix(void);
  std::array<float, 256> _delayL;
  std::array<float, 256> _delayR;
  std::array<float, 256> _delayS;

  // Voice stealing: the partial is faded out over a few hundred samples and
  // then terminated, while the note that took its place already sounds.
  bool  _damping;
  bool  _dampComplete;
  bool  _released = false;
  float _dampGain;
  float _dampFactor;       // Gain factor applied per sample while damping

  WaveGenerator *_LFO2;
  WaveGenerator *_LFO1own = nullptr;   // the JV's per-tone LFO1 (D-37); null elsewhere

  WaveOscillator *_waveOscillator;

  Pitch *_pitch;
  TVF *_tvf;
  TVA *_tva;

  float _pitchAdj;
};

}}  // namespace EmuSC::Gp

#endif  // __PARTIAL_H__
