// Standard MIDI File reader for emusc-render. See smf.h.

#include "smf.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace smf {

namespace {

struct Cursor {
  const uint8_t *p;
  const uint8_t *end;
  size_t left() const { return static_cast<size_t>(end - p); }
  uint8_t u8() {
    if (p >= end) throw std::runtime_error("SMF: unexpected end of track data");
    return *p++;
  }
  uint32_t vlq() {
    // Variable-length quantity: up to 4 bytes, MSB first, high bit = continue
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) {
      uint8_t b = u8();
      v = (v << 7) | (b & 0x7f);
      if (!(b & 0x80)) return v;
    }
    throw std::runtime_error("SMF: variable-length quantity longer than 4 bytes");
  }
};

uint32_t be32(const uint8_t *p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
}
uint16_t be16(const uint8_t *p) { return uint16_t((p[0] << 8) | p[1]); }

int channel_data_bytes(uint8_t status) {
  switch (status & 0xf0) {
    case 0xc0: case 0xd0: return 1;
    default:              return 2;   // 8x 9x Ax Bx Ex
  }
}

struct RawEvent {
  Kind kind;
  uint64_t tick;
  int track;
  uint32_t seq;
  std::vector<uint8_t> bytes;
};

struct TempoChange {
  uint64_t tick;
  uint32_t us_per_qn;
  int track;
  uint32_t seq;
};

}  // namespace

File parse(const std::vector<uint8_t> &data) {
  File f;
  if (data.size() < 14 || std::string(data.begin(), data.begin() + 4) != "MThd")
    throw std::runtime_error("SMF: missing MThd header");
  uint32_t hlen = be32(&data[4]);
  if (hlen < 6 || 8 + hlen > data.size())
    throw std::runtime_error("SMF: bad MThd length");
  f.format  = be16(&data[8]);
  f.ntracks = be16(&data[10]);
  uint16_t division = be16(&data[12]);

  if (f.format != 0 && f.format != 1)
    throw std::runtime_error("SMF: only format 0 and 1 are supported (got format " +
                             std::to_string(f.format) + ")");

  if (division & 0x8000) {
    // SMPTE time: high byte is negative frames-per-second, low byte ticks/frame
    f.smpte = true;
    int neg = static_cast<int8_t>(division >> 8);
    f.fps = -neg;
    f.ticks_per_frame = division & 0xff;
    if (f.ticks_per_frame == 0 ||
        !(f.fps == 24 || f.fps == 25 || f.fps == 29 || f.fps == 30))
      throw std::runtime_error("SMF: unsupported SMPTE division");
    // 29 means 29.97 (30000/1001) drop-frame. seconds = tick / (fps * tpf);
    // for 29.97: seconds = tick * 1001 / (30000 * tpf)
    if (f.fps == 29) f.time_den = 30000ull * f.ticks_per_frame;
    else             f.time_den = uint64_t(f.fps) * f.ticks_per_frame;
  } else {
    f.ppqn = division;
    if (f.ppqn == 0) throw std::runtime_error("SMF: division of zero ticks per quarter note");
    f.time_den = uint64_t(f.ppqn) * 1000000ull;
  }

  // ---- Pass 1: read every track into raw events with absolute ticks --------
  std::vector<RawEvent>    raw;
  std::vector<TempoChange> tempi;
  std::vector<std::pair<uint64_t, int>> eots;   // (tick, track)

  // A file with a truncated or corrupted chunk anywhere still renders
  // everything up to the damage: files in the wild are truncated or
  // corrupted often enough that refusing the whole song over one bad byte
  // would lose music every other player still manages to render. Only the
  // header (already validated above, since without it nothing can be
  // interpreted at all) is a hard failure; every per-chunk and per-track
  // problem below stops just that chunk or track and keeps whatever
  // parsed before it, from it and from every other track.
  size_t pos = 8 + hlen;
  int track_no = 0;
  while (pos + 8 <= data.size()) {
    std::string tag(data.begin() + pos, data.begin() + pos + 4);
    uint32_t len = be32(&data[pos + 4]);
    size_t body = pos + 8;
    if (len > data.size() - body)
      len = static_cast<uint32_t>(data.size() - body);   // truncated: use what's there
    if (tag != "MTrk") {          // alien chunks are to be skipped (spec)
      pos = body + len;
      continue;
    }

    Cursor c{&data[body], &data[body + len]};
    uint64_t tick = 0;
    uint8_t running = 0;
    uint32_t seq = 0;
    std::vector<uint8_t> pending_sysex;   // multi-packet F0 ... F7 reassembly
    bool ended = false;

    try {
      while (c.left() > 0 && !ended) {
        tick += c.vlq();
        uint8_t b = c.u8();
        uint8_t status;
        if (b & 0x80) {
          status = b;
        } else {
          if (running == 0) throw std::runtime_error("SMF: data byte without running status");
          status = running;
          c.p--;          // re-read b as the first data byte
        }

        if (status < 0xf0) {
          running = status;
          int n = channel_data_bytes(status);
          RawEvent e{Kind::Channel, tick, track_no, seq++, {}};
          e.bytes.push_back(status);
          for (int i = 0; i < n; i++) {
            uint8_t d = c.u8();
            if (d & 0x80) throw std::runtime_error("SMF: status byte where data byte expected");
            e.bytes.push_back(d);
          }
          raw.push_back(std::move(e));
        } else if (status == 0xf0) {
          // System exclusive: F0 <len> <bytes>. Complete iff it ends in F7.
          // Running status is cancelled by SysEx and meta events.
          running = 0;
          uint32_t n = c.vlq();
          if (n > c.left()) throw std::runtime_error("SMF: SysEx length runs past track end");
          pending_sysex.clear();
          pending_sysex.push_back(0xf0);
          pending_sysex.insert(pending_sysex.end(), c.p, c.p + n);
          c.p += n;
          if (!pending_sysex.empty() && pending_sysex.back() == 0xf7) {
            raw.push_back(RawEvent{Kind::SysEx, tick, track_no, seq++, pending_sysex});
            pending_sysex.clear();
          }
          // else: continued by following F7 packets
        } else if (status == 0xf7) {
          // Either a continuation packet of a multi-packet SysEx, or an
          // "escape" carrying arbitrary bytes (which we do not forward).
          running = 0;
          uint32_t n = c.vlq();
          if (n > c.left()) throw std::runtime_error("SMF: F7 length runs past track end");
          if (!pending_sysex.empty()) {
            pending_sysex.insert(pending_sysex.end(), c.p, c.p + n);
            if (!pending_sysex.empty() && pending_sysex.back() == 0xf7) {
              // Delivered at the time of the packet that completes it.
              raw.push_back(RawEvent{Kind::SysEx, tick, track_no, seq++, pending_sysex});
              pending_sysex.clear();
            }
          }
          c.p += n;
        } else if (status == 0xff) {
          running = 0;
          uint8_t type = c.u8();
          uint32_t n = c.vlq();
          if (n > c.left()) throw std::runtime_error("SMF: meta length runs past track end");
          std::vector<uint8_t> bytes;
          bytes.push_back(type);
          bytes.insert(bytes.end(), c.p, c.p + n);
          c.p += n;
          if (type == 0x51 && n == 3) {
            uint32_t us = (uint32_t(bytes[1]) << 16) | (uint32_t(bytes[2]) << 8) | bytes[3];
            // A length other than 3, or a tempo of 0, is a malformed Set
            // Tempo: it is still recorded below as an ordinary meta event,
            // it just never becomes a tempo change.
            if (us != 0) tempi.push_back(TempoChange{tick, us, track_no, seq});
          } else if (type == 0x2f) {
            eots.emplace_back(tick, track_no);
            ended = true;
          }
          raw.push_back(RawEvent{Kind::Meta, tick, track_no, seq++, std::move(bytes)});
        } else {
          // System common / realtime bytes (F1..F6, F8..FE) are not legal in
          // an SMF track outside an F7 escape; treat as malformed.
          throw std::runtime_error("SMF: unexpected status byte 0x" +
                                   std::to_string(status) + " in track");
        }
      }
    } catch (const std::runtime_error &) {
      // Stop this track where the damage is; everything it already pushed
      // to raw/tempi/eots stays, and every other track is unaffected. An
      // incomplete multi-packet SysEx at that point is discarded rather
      // than forwarded as a partial message.
    }
    if (!ended) eots.emplace_back(tick, track_no);   // track without End Of Track meta

    pos = body + len;
    track_no++;
  }
  f.ntracks = static_cast<uint16_t>(track_no);   // the header's count may be wrong

  // ---- Pass 2: tempo map -> absolute time for every event -------------------
  // Tempo changes from all tracks apply globally (format 1 puts them in track 0
  // by convention, but merging is the safe general rule). Order by tick, then
  // by track/sequence so simultaneous changes resolve deterministically.
  std::stable_sort(tempi.begin(), tempi.end(), [](const TempoChange &a, const TempoChange &b) {
    if (a.tick != b.tick) return a.tick < b.tick;
    if (a.track != b.track) return a.track < b.track;
    return a.seq < b.seq;
  });
  f.n_tempo_changes = tempi.size();

  // time_of(tick): for metrical time, sum over tempo segments of
  //   delta_ticks * us_per_qn  (units: tick-microseconds; divide by ppqn*1e6)
  // For SMPTE time the tempo map is irrelevant: time is tick / (fps*tpf),
  // with 29.97 handled by the 1001/30000 scaling in time_den.
  auto time_of = [&](uint64_t tick) -> uint64_t {
    if (f.smpte) return (f.fps == 29) ? tick * 1001ull : tick;
    uint64_t acc = 0, last_tick = 0;
    uint32_t tempo = 500000;   // SMF default: 120 bpm
    for (const TempoChange &tc : tempi) {
      if (tc.tick >= tick) break;
      acc += (tc.tick - last_tick) * uint64_t(tempo);
      last_tick = tc.tick;
      tempo = tc.us_per_qn;
    }
    acc += (tick - last_tick) * uint64_t(tempo);
    return acc;
  };

  f.events.reserve(raw.size());
  for (RawEvent &r : raw) {
    Event e;
    e.kind = r.kind;
    e.tick = r.tick;
    e.track = r.track;
    e.seq = r.seq;
    e.time_num = time_of(r.tick);
    e.bytes = std::move(r.bytes);
    f.events.push_back(std::move(e));
  }
  std::stable_sort(f.events.begin(), f.events.end(), [](const Event &a, const Event &b) {
    if (a.time_num != b.time_num) return a.time_num < b.time_num;
    if (a.track != b.track) return a.track < b.track;
    return a.seq < b.seq;
  });

  for (auto &eot : eots)
    f.end_of_track_num = std::max(f.end_of_track_num, time_of(eot.first));

  return f;
}

File load(const std::string &path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open MIDI file: " + path);
  std::vector<uint8_t> data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return parse(data);
}

// num * rate / den rounded half up, in 64-bit integers alone: the product as
// two words, then one quotient bit per step. Exact, so a target without a
// 128-bit integer places every event on the sample one with it does, and no
// result depends on the precision the x87 is set to.
uint64_t to_sample_portable(uint64_t num, uint64_t den, uint64_t rate) {
  const uint64_t a0 = num & 0xffffffffu, a1 = num >> 32;
  const uint64_t b0 = rate & 0xffffffffu, b1 = rate >> 32;
  const uint64_t mid = a1 * b0 + ((a0 * b0) >> 32);
  const uint64_t mid2 = a0 * b1 + (mid & 0xffffffffu);
  const uint64_t hi = a1 * b1 + (mid >> 32) + (mid2 >> 32);
  const uint64_t lo = (mid2 << 32) | ((a0 * b0) & 0xffffffffu);

  uint64_t quotient = 0, remainder = 0;
  for (int bit = 127; bit >= 0; bit--) {
    const bool carry = (remainder >> 63) != 0;
    const uint64_t word = bit >= 64 ? hi : lo;
    remainder = (remainder << 1) | ((word >> (bit & 63)) & 1u);
    if (carry || remainder >= den) {
      remainder -= den;
      if (bit < 64) quotient |= UINT64_C(1) << bit;
    }
  }
  return quotient + (remainder >= den - remainder ? 1 : 0);
}

uint64_t to_sample(uint64_t num, uint64_t den, uint64_t rate) {
#ifdef __SIZEOF_INT128__
  unsigned __int128 n = static_cast<unsigned __int128>(num) * rate;
  unsigned __int128 d = den;
  return static_cast<uint64_t>((2 * n + d) / (2 * d));   // round half up
#else
  return to_sample_portable(num, den, rate);
#endif
}

}  // namespace smf
