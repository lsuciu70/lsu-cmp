// OBD2 requests the ESP32 may put on the CAN bus, and the ISO-TP flow
// control it answers multi-frame responses with (SPEC.md §9). Shared by the
// firmware and the host tests; platform independent.
//
// Only standard OBD2 (SAE J1979 / ISO 15765-4, 11-bit IDs, 500 kbit/s):
//   request    0x7DF (functional, all emission-related ECUs)
//   responses  0x7E8..0x7EF (ECU n answers on 0x7E8 + n)
//   flow ctrl  0x7E0..0x7E7 (physical address of ECU n, 0x7E0 + n)
// Allowed: mode 01 (current data) and mode 09 (vehicle information), any
// PID. Both only read; nothing that clears codes, writes or resets.
#pragma once

#include <stdint.h>
#include <string.h>

namespace obd {

constexpr uint32_t kFunctionalRequestId = 0x7DF;
constexpr uint32_t kFirstResponseId = 0x7E8;
constexpr uint32_t kLastResponseId = 0x7EF;
constexpr uint32_t kResponseToPhysical = 8;  // 0x7E8 + n -> 0x7E0 + n

constexpr uint8_t kModeCurrentData = 0x01;
constexpr uint8_t kModeVehicleInfo = 0x09;
constexpr uint8_t kPositiveResponse = 0x40;  // added to the mode
constexpr uint8_t kNegativeResponse = 0x7F;

// ISO 15765-4 requires DLC 8; the value of unused bytes is not specified
// and receivers ignore it. 0xAA: what the Golf 7 engine ECU pads its own
// answers with (in-car test, 2026-10-17), not taken from any VW document.
constexpr uint8_t kPadding = 0xAA;

// ISO-TP protocol control information, high nibble of byte 0.
constexpr uint8_t kPciSingle = 0x0;
constexpr uint8_t kPciFirst = 0x1;
constexpr uint8_t kPciConsecutive = 0x2;
constexpr uint8_t kPciFlowControl = 0x3;

// One request may carry up to 6 PIDs (SAE J1979 on CAN), mode 01 only;
// the ECU answers them in one (multi-frame) response, PID + data each.
constexpr int kMaxPidsPerRequest = 6;

inline bool isAllowedRequest(uint8_t mode, uint8_t /*pid*/) {
  return mode == kModeCurrentData || mode == kModeVehicleInfo;
}

inline bool isAllowedRequest(uint8_t mode, const uint8_t* pids, int count) {
  if (count < 1 || count > kMaxPidsPerRequest) return false;
  if (count > 1 && mode != kModeCurrentData) return false;
  for (int i = 0; i < count; i++)
    if (!isAllowedRequest(mode, pids[i])) return false;
  return true;
}

// Data bytes of a mode 01 PID's answer (SAE J1979), 0 if not known here.
// Needed to split a multi-PID answer into its values.
inline int mode01DataLength(uint8_t pid) {
  if (pid % 0x20 == 0) return 4;  // supported-PID bitmaps 00, 20, 40, ...
  switch (pid) {
    case 0x01: case 0x02: case 0x41:
    case 0x24: case 0x25: case 0x26: case 0x27: case 0x28: case 0x29: case 0x2A: case 0x2B:
    case 0x34: case 0x35: case 0x36: case 0x37: case 0x38: case 0x39: case 0x3A: case 0x3B:
    case 0x4F: case 0x50:
      return 4;
    case 0x03: case 0x0C: case 0x10: case 0x14: case 0x15: case 0x16: case 0x17: case 0x18:
    case 0x19: case 0x1A: case 0x1B: case 0x1F: case 0x21: case 0x22: case 0x23: case 0x31:
    case 0x32: case 0x3C: case 0x3D: case 0x3E: case 0x3F: case 0x42: case 0x43: case 0x44:
    case 0x4D: case 0x4E: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57: case 0x58:
    case 0x59: case 0x5D: case 0x5E:
      return 2;
    case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09: case 0x0A: case 0x0B:
    case 0x0D: case 0x0E: case 0x0F: case 0x11: case 0x12: case 0x13: case 0x1C: case 0x1D:
    case 0x1E: case 0x2C: case 0x2D: case 0x2E: case 0x2F: case 0x30: case 0x33: case 0x45:
    case 0x46: case 0x47: case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x51:
    case 0x52: case 0x5A: case 0x5B: case 0x5C: case 0x5F:
      return 1;
    default:
      return 0;
  }
}

// Single frame: length 2, mode, PID, padding.
// Single frame: length, mode, 1..6 PIDs, padding.
inline void buildRequest(uint8_t mode, const uint8_t* pids, int count, uint8_t data[8]) {
  memset(data, kPadding, 8);
  data[0] = (kPciSingle << 4) | (1 + count);
  data[1] = mode;
  memcpy(data + 2, pids, count);
}

inline void buildRequest(uint8_t mode, uint8_t pid, uint8_t data[8]) {
  buildRequest(mode, &pid, 1, data);
}

inline bool isResponseId(uint32_t id, bool extended) {
  return !extended && id >= kFirstResponseId && id <= kLastResponseId;
}

// First frame of a multi-frame response (e.g. the VIN, mode 09 PID 02),
// which the ECU only continues after a flow control from the tester.
inline bool isFirstFrame(uint32_t id, bool extended, uint8_t dlc, const uint8_t* data) {
  return isResponseId(id, extended) && dlc >= 2 && (data[0] >> 4) == kPciFirst;
}

inline uint32_t flowControlId(uint32_t responseId) { return responseId - kResponseToPhysical; }

// Flow control "continue to send": block size 0 (no further flow control),
// STmin 0 (consecutive frames back to back).
inline void buildFlowControl(uint8_t data[8]) {
  memset(data, kPadding, 8);
  data[0] = kPciFlowControl << 4;
  data[1] = 0;
  data[2] = 0;
}

// --- Grouping watched PIDs (several per request) ---

// Takes the next group from the round-robin list pids[0..n), starting at
// `start`: up to `max` PIDs whose answer length is known (so clients can
// split the answer), or a single PID of unknown length on its own.
// Writes them to out[] and returns how many were taken (0 if n == 0).
inline int nextPidGroup(const uint8_t* pids, int n, int start, int max, uint8_t* out) {
  if (n <= 0 || max <= 0) return 0;
  if (max > n) max = n;
  uint8_t first = pids[start % n];
  out[0] = first;
  if (mode01DataLength(first) == 0) return 1;
  int taken = 1;
  while (taken < max) {
    uint8_t pid = pids[(start + taken) % n];
    if (mode01DataLength(pid) == 0) break;  // goes alone, next time
    out[taken++] = pid;
  }
  return taken;
}

// Number of (PID, data) pairs in a complete positive mode 01 answer r[0..n)
// (r[0] == 0x41). Stops at a PID of unknown length, which is still counted.
// 0 if r is not a positive mode 01 answer.
inline int countMode01Values(const uint8_t* r, size_t n) {
  if (n < 2 || r[0] != kPositiveResponse + kModeCurrentData) return 0;
  int count = 0;
  size_t pos = 1;
  while (pos < n) {
    count++;
    int len = mode01DataLength(r[pos]);
    if (len == 0) break;
    pos += 1 + size_t(len);
  }
  return count;
}

// Reassembles one ISO-TP message (single frame, or first frame plus
// consecutive frames) from the frames of one response ID.
class IsoTpRx {
 public:
  static constexpr size_t kMaxLength = 64;  // plenty for mode 01 answers

  // Feeds one frame; true when it completes a message (see data(),
  // length()). A lost or out-of-order frame drops the message.
  bool feed(const uint8_t* d, uint8_t dlc) {
    if (dlc < 1) return false;
    switch (d[0] >> 4) {
      case kPciSingle: {
        size_t len = d[0] & 0x0F;
        if (len == 0 || len + 1 > dlc || len > kMaxLength) return false;
        memcpy(_buf, d + 1, len);
        _len = _have = len;
        _active = false;
        return true;
      }
      case kPciFirst: {
        if (dlc < 2) return false;
        _len = size_t(d[0] & 0x0F) << 8 | d[1];
        if (_len > kMaxLength || _len < 7) {
          _active = false;
          return false;
        }
        _have = dlc - 2;
        memcpy(_buf, d + 2, _have);
        _nextSeq = 1;
        _active = true;
        return false;
      }
      case kPciConsecutive: {
        if (!_active || (d[0] & 0x0F) != _nextSeq) {
          _active = false;
          return false;
        }
        _nextSeq = (_nextSeq + 1) & 0x0F;
        size_t n = dlc - 1;
        if (_have + n > _len) n = _len - _have;
        memcpy(_buf + _have, d + 1, n);
        _have += n;
        if (_have < _len) return false;
        _active = false;
        return true;
      }
      default:
        return false;
    }
  }

  const uint8_t* data() const { return _buf; }
  size_t length() const { return _len; }

 private:
  uint8_t _buf[kMaxLength];
  size_t _len = 0, _have = 0;
  uint8_t _nextSeq = 1;
  bool _active = false;
};

}  // namespace obd
