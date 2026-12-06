// Bus detection verdicts and per-ECU supported PIDs.
#include <lsu_bus.h>
#include <unity.h>

namespace {

void test_judge_listen() {
  TEST_ASSERT_EQUAL(bus::kQuiet, bus::judgeListen(0, 0));
  TEST_ASSERT_EQUAL(bus::kQuiet, bus::judgeListen(0, 2));   // ignition change noise
  TEST_ASSERT_EQUAL(bus::kErrors, bus::judgeListen(0, 3));  // wrong bitrate
  TEST_ASSERT_EQUAL(bus::kClean, bus::judgeListen(4, 0));   // the Golf's 0x17F00010
  TEST_ASSERT_EQUAL(bus::kClean, bus::judgeListen(500, 2));
  TEST_ASSERT_EQUAL(bus::kErrors, bus::judgeListen(100, 10));  // CAN-FD: classic frames + errors
  TEST_ASSERT_EQUAL(bus::kClean, bus::judgeListen(100, 9));
}

void test_may_transmit() {
  TEST_ASSERT_FALSE(bus::mayTransmit(bus::kListening));
  TEST_ASSERT_TRUE(bus::mayTransmit(bus::kSilent));
  TEST_ASSERT_TRUE(bus::mayTransmit(bus::kReady));
  TEST_ASSERT_FALSE(bus::mayTransmit(bus::kUnsupported));
  TEST_ASSERT_FALSE(bus::mayTransmit(bus::kTxErrors));
  TEST_ASSERT_EQUAL_STRING("not supported", bus::stateName(bus::kUnsupported));
}

// The Golf's discovery answers (2026-12-06).
void test_golf_discovery() {
  bus::EcuPids e;
  e.id = 0x7E8;
  const uint8_t b00[] = {0x98, 0x3B, 0xA0, 0x13};
  e.applyMode01Bitmap(0x00, b00);
  TEST_ASSERT_EQUAL_HEX8(0x20, e.nextBitmap);
  TEST_ASSERT_TRUE(e.supports(0x01, 0x0C));
  TEST_ASSERT_FALSE(e.supports(0x01, 0x0A));
  const uint8_t b20[] = {0xB8, 0x01, 0xA0, 0x01};
  e.applyMode01Bitmap(0x20, b20);
  const uint8_t b40[] = {0xCC, 0xD2, 0x00, 0x01};
  e.applyMode01Bitmap(0x40, b40);
  TEST_ASSERT_TRUE(e.supports(0x01, 0x49));
  TEST_ASSERT_EQUAL_HEX8(0x60, e.nextBitmap);
  const uint8_t b60[] = {0x02, 0x80, 0x03, 0x01};  // 67 69 77 78 80
  e.applyMode01Bitmap(0x60, b60);
  TEST_ASSERT_TRUE(e.supports(0x01, 0x78));
  TEST_ASSERT_EQUAL_HEX8(0x80, e.nextBitmap);
  const uint8_t b80[] = {0x00, 0x20, 0x00, 0x00};  // 8B
  e.applyMode01Bitmap(0x80, b80);
  TEST_ASSERT_TRUE(e.supports(0x01, 0x8B));
  TEST_ASSERT_TRUE(e.mode01Done);
  TEST_ASSERT_EQUAL_HEX8(0, e.nextBitmap);
  TEST_ASSERT_EQUAL(36, e.countMode01());  // 32 data PIDs + bitmaps 20 40 60 80
  TEST_ASSERT_FALSE(e.done());             // 09 00 still missing
}

void test_last_bitmap_ends_mode01() {
  bus::EcuPids e;
  const uint8_t b00[] = {0x00, 0x00, 0x00, 0x00};  // nothing beyond 01 00
  e.applyMode01Bitmap(0x00, b00);
  TEST_ASSERT_TRUE(e.mode01Done);
  TEST_ASSERT_EQUAL_HEX8(0, e.nextBitmap);
  const uint8_t b09[] = {0x54, 0x60, 0x00, 0x00};  // the Golf's 09 00: 02 04 06 0A 0B
  e.applyMode09Bitmap(b09);
  TEST_ASSERT_TRUE(e.supports(0x09, 0x02));
  TEST_ASSERT_TRUE(e.supports(0x09, 0x0B));
  TEST_ASSERT_FALSE(e.supports(0x09, 0x03));
  TEST_ASSERT_TRUE(e.done());
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_judge_listen);
  RUN_TEST(test_may_transmit);
  RUN_TEST(test_golf_discovery);
  RUN_TEST(test_last_bitmap_ends_mode01);
  return UNITY_END();
}
