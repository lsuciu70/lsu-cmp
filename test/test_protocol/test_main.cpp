// Round-trip and layout tests for the subscription protocol.
#include <lsu_protocol.h>
#include <unity.h>

namespace {

void test_subscribe_round_trip() {
  uint8_t buf[lsu::kSubscribeSize];
  lsu::encodeSubscribe(0x0102030405060708ULL, buf);
  const uint8_t expected[] = {'L', 'S', 'U', 'S', 1, 2, 3, 4, 5, 6, 7, 8};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, sizeof(expected));
  uint64_t t = 0;
  TEST_ASSERT_TRUE(lsu::decodeSubscribe(buf, sizeof(buf), t));
  TEST_ASSERT_EQUAL_UINT64(0x0102030405060708ULL, t);
  TEST_ASSERT_FALSE(lsu::decodeSubscribe(buf, sizeof(buf) - 1, t));
}

void test_unsubscribe() {
  TEST_ASSERT_TRUE(lsu::isUnsubscribe(lsu::kMagicUnsubscribe, 4));
  TEST_ASSERT_FALSE(lsu::isUnsubscribe(lsu::kMagicSubscribe, 4));
}

void test_status_round_trip() {
  lsu::Status in = {lsu::kCanBusOff, 500, 100000, 99000, 7, 3, 12, 5, 1, 3600};
  uint8_t buf[lsu::kStatusSize];
  lsu::encodeStatus(in, buf);
  TEST_ASSERT_EQUAL_HEX8('A', buf[3]);
  TEST_ASSERT_EQUAL_HEX8(lsu::kStatusVersion, buf[4]);
  TEST_ASSERT_EQUAL_HEX8(0x01, buf[6]);  // 500 = 0x01F4
  TEST_ASSERT_EQUAL_HEX8(0xF4, buf[7]);
  lsu::Status out;
  TEST_ASSERT_TRUE(lsu::decodeStatus(buf, sizeof(buf), out));
  TEST_ASSERT_EQUAL(in.canState, out.canState);
  TEST_ASSERT_EQUAL(in.bitrateKbps, out.bitrateKbps);
  TEST_ASSERT_EQUAL(in.canRx, out.canRx);
  TEST_ASSERT_EQUAL(in.sent, out.sent);
  TEST_ASSERT_EQUAL(in.queueFull, out.queueFull);
  TEST_ASSERT_EQUAL(in.sendErrors, out.sendErrors);
  TEST_ASSERT_EQUAL(in.busErrors, out.busErrors);
  TEST_ASSERT_EQUAL(in.rxMissed, out.rxMissed);
  TEST_ASSERT_EQUAL(in.rxOverrun, out.rxOverrun);
  TEST_ASSERT_EQUAL(in.uptimeS, out.uptimeS);
  TEST_ASSERT_EQUAL_STRING("bus-off", lsu::canStateName(out.canState));
}

void test_status_v2_fields_and_v1_compat() {
  lsu::Status in = {lsu::kCanRunning, 500, 1, 2, 3, 4, 5, 6, 7, 8};
  in.busState = 4;
  in.idBits = 11;
  in.ecuCount = 1;
  in.discovery = 0x1234;
  uint8_t buf[lsu::kStatusSize];
  lsu::encodeStatus(in, buf);
  TEST_ASSERT_EQUAL_HEX8(2, buf[4]);
  lsu::Status out;
  TEST_ASSERT_TRUE(lsu::decodeStatus(buf, sizeof(buf), out));
  TEST_ASSERT_EQUAL(4, out.busState);
  TEST_ASSERT_EQUAL(11, out.idBits);
  TEST_ASSERT_EQUAL(1, out.ecuCount);
  TEST_ASSERT_EQUAL_HEX16(0x1234, out.discovery);
  // A version 1 STATUS (older firmware, recordings): first 40 bytes.
  buf[4] = 1;
  TEST_ASSERT_TRUE(lsu::decodeStatus(buf, lsu::kStatusSizeV1, out));
  TEST_ASSERT_EQUAL(500, out.bitrateKbps);
  TEST_ASSERT_EQUAL(lsu::kStateUnknown, out.busState);
  TEST_ASSERT_EQUAL(0, out.discovery);
  TEST_ASSERT_FALSE(lsu::decodeStatus(buf, lsu::kStatusSize, out));  // v1 marker, v2 size
}

void test_pids_round_trip() {
  lsu::EcuSupport in[2] = {};
  in[0].id = 0x7E8;
  in[0].mode01[0] = 0x983BA013;
  in[0].mode01[4] = 0x00200000;
  in[0].mode09 = 0x54600000;
  in[1].id = 0x7E9;
  uint8_t buf[lsu::kPidsMaxSize];
  size_t n = lsu::encodePids(7, in, 2, buf);
  TEST_ASSERT_EQUAL(7 + 2 * lsu::kPidsEcuSize, n);
  TEST_ASSERT_EQUAL_HEX8('P', buf[3]);
  TEST_ASSERT_EQUAL_HEX8(0x98, buf[11]);  // ECU 0, first bitmap byte
  lsu::EcuSupport out[lsu::kMaxEcus];
  uint16_t discovery = 0;
  int count = 0;
  TEST_ASSERT_TRUE(lsu::decodePids(buf, n, discovery, out, count));
  TEST_ASSERT_EQUAL(7, discovery);
  TEST_ASSERT_EQUAL(2, count);
  TEST_ASSERT_EQUAL_HEX32(0x7E8, out[0].id);
  TEST_ASSERT_EQUAL_HEX32(0x00200000, out[0].mode01[4]);
  TEST_ASSERT_EQUAL_HEX32(0x54600000, out[0].mode09);
  TEST_ASSERT_FALSE(lsu::decodePids(buf, n - 1, discovery, out, count));
  const uint8_t query[] = {'L', 'S', 'U', 'Q'};
  TEST_ASSERT_TRUE(lsu::isQueryPids(query, 4));
}

void test_status_not_confused_with_cmp() {
  const uint8_t cmpStart[] = {0x01, 0x00, 0x00, 0x01};
  TEST_ASSERT_FALSE(lsu::isStatus(cmpStart, sizeof(cmpStart)));
}

void test_request_round_trip() {
  uint8_t buf[lsu::kRequestSize];
  lsu::encodeRequest(0x01, 0x0C, buf);
  const uint8_t expected[] = {'L', 'S', 'U', 'R', 0x01, 0x0C};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, sizeof(expected));
  uint8_t mode = 0, pid = 0;
  TEST_ASSERT_TRUE(lsu::decodeRequest(buf, sizeof(buf), mode, pid));
  TEST_ASSERT_EQUAL_HEX8(0x01, mode);
  TEST_ASSERT_EQUAL_HEX8(0x0C, pid);
  TEST_ASSERT_FALSE(lsu::decodeRequest(buf, sizeof(buf) - 1, mode, pid));
  TEST_ASSERT_FALSE(lsu::decodeRequest(lsu::kMagicSubscribe, 4, mode, pid));
}

void test_multi_pid_request_round_trip() {
  const uint8_t pids[] = {0x0C, 0x0D, 0x0B};
  uint8_t buf[5 + lsu::kMaxRequestPids];
  size_t n = lsu::encodeRequest(0x01, pids, 3, buf);
  const uint8_t expected[] = {'L', 'S', 'U', 'R', 0x01, 0x0C, 0x0D, 0x0B};
  TEST_ASSERT_EQUAL(sizeof(expected), n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, n);
  uint8_t mode = 0, out[lsu::kMaxRequestPids];
  int count = 0;
  TEST_ASSERT_TRUE(lsu::decodeRequest(buf, n, mode, out, count));
  TEST_ASSERT_EQUAL(3, count);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(pids, out, 3);
  uint8_t pid;
  TEST_ASSERT_FALSE(lsu::decodeRequest(buf, n, mode, pid));  // single-PID reader
  uint8_t tooLong[13] = {'L', 'S', 'U', 'R', 0x01};
  TEST_ASSERT_FALSE(lsu::decodeRequest(tooLong, sizeof(tooLong), mode, out, count));
}

void test_request_result_round_trip() {
  uint8_t buf[lsu::kRequestResultSize];
  lsu::encodeRequestResult(0x09, 0x02, lsu::kRequestBusy, buf);
  const uint8_t expected[] = {'L', 'S', 'U', 'K', 0x09, 0x02, 3};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, sizeof(expected));
  uint8_t mode = 0, pid = 0, result = 0;
  TEST_ASSERT_TRUE(lsu::decodeRequestResult(buf, sizeof(buf), mode, pid, result));
  TEST_ASSERT_EQUAL_HEX8(0x09, mode);
  TEST_ASSERT_EQUAL_HEX8(0x02, pid);
  TEST_ASSERT_EQUAL_STRING("busy", lsu::requestResultName(result));
  TEST_ASSERT_FALSE(lsu::isStatus(buf, sizeof(buf)));
}

void test_watch_round_trip() {
  const lsu::WatchEntry in[] = {{0x01, 0x0C}, {0x01, 0x0D}, {0x01, 0x42}};
  uint8_t buf[lsu::kWatchMaxSize];
  size_t n = lsu::encodeWatch(in, 3, buf);
  const uint8_t expected[] = {'L', 'S', 'U', 'W', 3, 0x01, 0x0C, 0x01, 0x0D, 0x01, 0x42};
  TEST_ASSERT_EQUAL(sizeof(expected), n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, n);
  lsu::WatchEntry out[lsu::kMaxWatch];
  int count = 0;
  TEST_ASSERT_TRUE(lsu::decodeWatch(buf, n, out, count));
  TEST_ASSERT_EQUAL(3, count);
  TEST_ASSERT_EQUAL_HEX8(0x0D, out[1].pid);
  TEST_ASSERT_FALSE(lsu::decodeWatch(buf, n - 1, out, count));  // length mismatch
  buf[4] = lsu::kMaxWatch + 1;
  TEST_ASSERT_FALSE(lsu::decodeWatch(buf, n, out, count));      // too many
  uint8_t empty[5];
  TEST_ASSERT_EQUAL(5, lsu::encodeWatch(in, 0, empty));         // stop watching
  TEST_ASSERT_TRUE(lsu::decodeWatch(empty, 5, out, count));
  TEST_ASSERT_EQUAL(0, count);
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_subscribe_round_trip);
  RUN_TEST(test_unsubscribe);
  RUN_TEST(test_status_round_trip);
  RUN_TEST(test_status_not_confused_with_cmp);
  RUN_TEST(test_status_v2_fields_and_v1_compat);
  RUN_TEST(test_pids_round_trip);
  RUN_TEST(test_request_round_trip);
  RUN_TEST(test_multi_pid_request_round_trip);
  RUN_TEST(test_request_result_round_trip);
  RUN_TEST(test_watch_round_trip);
  return UNITY_END();
}
