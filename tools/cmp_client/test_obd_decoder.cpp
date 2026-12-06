// ObdDecoder on the bytes the Golf 7 sent on 2026-12-06 (recordings of the
// PID discovery). Run: ctest --test-dir tools/cmp_client/build
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>

#include "obd_decoder.h"

namespace {

int failures = 0;

cmp::CanFrame frame(std::initializer_list<int> bytes) {
  cmp::CanFrame f{};
  f.id = 0x7E8;
  f.dlc = 8;
  int i = 0;
  for (int b : bytes) f.data[i++] = uint8_t(b);
  for (; i < 8; i++) f.data[i] = 0xAA;
  return f;
}

// Feeds the frames; the last one must complete exactly one line, `expected`.
void expect(std::initializer_list<cmp::CanFrame> frames, const std::string& expected) {
  ObdDecoder d;
  std::vector<std::string> lines;
  for (const auto& f : frames) lines = d.feed(f, 8);
  std::string got = lines.size() == 1 ? lines[0] : "(" + std::to_string(lines.size()) + " lines)";
  if (got != expected) {
    fprintf(stderr, "expected: %s\n     got: %s\n", expected.c_str(), got.c_str());
    failures++;
  }
}

}  // namespace

int main() {
  expect({frame({0x06, 0x41, 0x01, 0x00, 0x0E, 0xEB, 0x03})}, "ECU 7E8  01 01  MIL off, 0 DTC(s), diesel");
  expect({frame({0x04, 0x41, 0x23, 0x0E, 0xCE})}, "ECU 7E8  01 23  fuel rail pressure = 379 bar");
  expect({frame({0x03, 0x41, 0x30, 0x35})}, "ECU 7E8  01 30  warm-ups since codes cleared = 53");
  expect({frame({0x04, 0x41, 0x31, 0x03, 0x0C})}, "ECU 7E8  01 31  distance since codes cleared = 780 km");
  expect({frame({0x05, 0x41, 0x67, 0x01, 0x42, 0x00})},
         "ECU 7E8  01 67  coolant temperature: sensor 1 26 °C");
  expect({frame({0x07, 0x41, 0x77, 0x03, 0x36, 0x33, 0x00, 0x00})},
         "ECU 7E8  01 77  charge air cooler temperature: sensor 1 14 °C, sensor 2 11 °C");
  expect({frame({0x10, 0x0B, 0x41, 0x78, 0x05, 0x06, 0xE7, 0x00}),
          frame({0x21, 0x00, 0x05, 0xAF, 0x00, 0x00})},
         "ECU 7E8  01 78  exhaust gas temperature: sensor 1 136.7 °C, sensor 3 105.5 °C");
  expect({frame({0x10, 0x13, 0x49, 0x04, 0x01, '0', '4', 'L'}),
          frame({0x21, '0', '5', '6', 'G', 'T', '3', '7'}),
          frame({0x22, '5', '7', 'B', 'E', 'A', 'D'})},
         "ECU 7E8  09 04  calibration ID: 04L056GT3757BEAD");
  expect({frame({0x07, 0x49, 0x06, 0x01, 0xD7, 0xAA, 0xEF, 0xF7})}, "ECU 7E8  09 06  CVN: D7 AA EF F7");
  if (failures) {
    fprintf(stderr, "%d check(s) failed\n", failures);
    return 1;
  }
  puts("OBD decoder tests passed");
  return 0;
}
