// Detecting an unknown car's bus safely, and what its ECUs support
// (SPEC.md §10). Shared by the firmware and the host tests; platform
// independent.
//
// The board transmits nothing until it has evidence it is safe:
//   1. Listen-only at 500 kbit/s for kListenMs: clean frames confirm the
//      bitrate; only errors -> listen at 250 kbit/s; errors there too ->
//      the bus is not supported (CAN-FD or else): stay passive until
//      restart; silence -> keep listening, nothing is known yet.
//   2. Confirmed bitrate: ACK (normal mode), still no frame sent.
//   3. Only when a client asks for data: probe with 01 00 (11-bit IDs);
//      on silence the bitrate is assumed to be 500 kbit/s. Bus errors
//      after our own transmissions -> back to listen-only until restart.
//   4. First answer: discovery (01 00, 20, 40, ... and 09 00 per ECU).
#pragma once

#include <stdint.h>
#include <string.h>

namespace bus {

constexpr uint32_t kListenMs = 2000;

enum State : uint8_t {
  kListening = 0,    // listen-only, judging the current bitrate
  kSilent = 1,       // listen-only, nothing heard yet (e.g. ignition off)
  kConfirmed = 2,    // clean frames seen: bitrate known, ACKing
  kProbing = 3,      // a client wants data: OBD2 probe sent, no answer yet
  kReady = 4,        // an ECU answered: requests allowed
  kUnsupported = 5,  // errors at both bitrates: passive until restart
  kTxErrors = 6,     // errors after our transmissions: passive until restart
};

inline const char* stateName(uint8_t s) {
  static const char* kNames[] = {"listening", "silent", "confirmed", "probing",
                                 "ready", "not supported", "tx errors"};
  return s <= kTxErrors ? kNames[s] : "?";
}

inline bool mayTransmit(uint8_t s) { return s == kSilent || s == kConfirmed || s == kProbing || s == kReady; }

// Verdict of one listening window.
enum Verdict : uint8_t { kQuiet, kClean, kErrors };

// Errors win once there are a few of them and they are not rare next to
// the good frames (a CAN-FD bus mixes clean classic frames with errors).
// One or two errors alone, e.g. at an ignition change, count as quiet.
inline Verdict judgeListen(uint32_t frames, uint32_t errors) {
  if (errors >= 3 && errors * 10 >= frames) return kErrors;
  if (frames > 0) return kClean;
  return kQuiet;
}

// After our own transmissions: this many new bus errors within
// kTxErrorWindowMs send the board back to listen-only. The Golf showed 1-2
// errors at ignition changes, so a few are tolerated.
constexpr uint32_t kTxErrorLimit = 8;
constexpr uint32_t kTxErrorWindowMs = 2000;

// --- Supported PIDs, per ECU ---

struct EcuPids {
  uint32_t id = 0;             // response ID, e.g. 0x7E8
  uint32_t mode01[8] = {};     // bit (pid - 1): PIDs 0x01 .. 0x100
  uint32_t mode09 = 0;         // bit (pid - 1): PIDs 0x01 .. 0x20
  uint8_t nextBitmap = 0;      // next 01 xx bitmap to ask for, 0 = none
  bool mode01Done = false;
  bool mode09Done = false;

  bool done() const { return mode01Done && mode09Done; }

  bool supports(uint8_t mode, uint8_t pid) const {
    if (pid == 0) return false;
    if (mode == 0x01) return mode01[(pid - 1) / 32] & (0x80000000u >> ((pid - 1) % 32));
    if (mode == 0x09) return pid <= 32 && (mode09 & (0x80000000u >> (pid - 1)));
    return false;
  }

  // Answer to 01 <base> (base = 00, 20, 40, ...): 4 bytes, bit 31 = PID
  // base+1. Decides whether the next bitmap (base+0x20) is asked for.
  void applyMode01Bitmap(uint8_t base, const uint8_t* v) {
    if (base % 0x20 != 0) return;
    mode01[base / 32] = uint32_t(v[0]) << 24 | uint32_t(v[1]) << 16 | uint32_t(v[2]) << 8 | v[3];
    bool more = base < 0xE0 && (v[3] & 1);  // PID base+0x20 supported
    nextBitmap = more ? uint8_t(base + 0x20) : 0;
    mode01Done = !more;
  }

  void applyMode09Bitmap(const uint8_t* v) {
    mode09 = uint32_t(v[0]) << 24 | uint32_t(v[1]) << 16 | uint32_t(v[2]) << 8 | v[3];
    mode09Done = true;
  }

  int countMode01() const {
    int n = 0;
    for (uint32_t w : mode01)
      for (; w; w &= w - 1) n++;
    return n;
  }
};

}  // namespace bus
