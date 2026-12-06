// OBD2 request whitelist, request frame and ISO-TP flow control.
#include <lsu_obd.h>
#include <unity.h>

namespace {

void test_whitelist() {
  TEST_ASSERT_TRUE(obd::isAllowedRequest(0x01, 0x0C));
  TEST_ASSERT_TRUE(obd::isAllowedRequest(0x09, 0x02));
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x03, 0x00));  // read DTCs: later
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x04, 0x00));  // clear DTCs
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x10, 0x03));  // UDS session control
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x11, 0x01));  // UDS ECU reset
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x22, 0xF1));  // UDS read by id
}

void test_request_frame() {
  uint8_t data[8];
  obd::buildRequest(0x01, 0x0C, data);
  const uint8_t expected[] = {0x02, 0x01, 0x0C, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, data, 8);
}

void test_multi_pid_request() {
  const uint8_t pids[] = {0x0C, 0x0D, 0x0B, 0x05, 0x42, 0x10};
  uint8_t data[8];
  obd::buildRequest(0x01, pids, 6, data);
  const uint8_t expected[] = {0x07, 0x01, 0x0C, 0x0D, 0x0B, 0x05, 0x42, 0x10};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, data, 8);
  obd::buildRequest(0x01, pids, 2, data);
  const uint8_t two[] = {0x03, 0x01, 0x0C, 0x0D, 0xAA, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(two, data, 8);

  TEST_ASSERT_TRUE(obd::isAllowedRequest(0x01, pids, 6));
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x01, pids, 0));
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x01, pids, 7));
  const uint8_t vin[] = {0x02, 0x0A};
  TEST_ASSERT_TRUE(obd::isAllowedRequest(0x09, vin, 1));
  TEST_ASSERT_FALSE(obd::isAllowedRequest(0x09, vin, 2));  // several PIDs: mode 01 only
}

void test_mode01_data_lengths() {
  TEST_ASSERT_EQUAL(4, obd::mode01DataLength(0x00));
  TEST_ASSERT_EQUAL(4, obd::mode01DataLength(0x60));
  TEST_ASSERT_EQUAL(4, obd::mode01DataLength(0x01));
  TEST_ASSERT_EQUAL(2, obd::mode01DataLength(0x0C));
  TEST_ASSERT_EQUAL(1, obd::mode01DataLength(0x0D));
  TEST_ASSERT_EQUAL(2, obd::mode01DataLength(0x42));
  TEST_ASSERT_EQUAL(1, obd::mode01DataLength(0x49));
  TEST_ASSERT_EQUAL(4, obd::mode01DataLength(0x24));
  TEST_ASSERT_EQUAL(0, obd::mode01DataLength(0x61));  // not known here
}

void test_next_pid_group() {
  const uint8_t pids[] = {0x0C, 0x0D, 0x0B, 0x05, 0x42, 0x10, 0x49, 0x04};
  uint8_t out[6];
  TEST_ASSERT_EQUAL(6, obd::nextPidGroup(pids, 8, 0, 6, out));
  const uint8_t first[] = {0x0C, 0x0D, 0x0B, 0x05, 0x42, 0x10};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(first, out, 6);
  TEST_ASSERT_EQUAL(6, obd::nextPidGroup(pids, 8, 6, 6, out));  // wraps around
  const uint8_t wrap[] = {0x49, 0x04, 0x0C, 0x0D, 0x0B, 0x05};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(wrap, out, 6);
  TEST_ASSERT_EQUAL(3, obd::nextPidGroup(pids, 3, 0, 6, out));   // fewer than 6 watched
  TEST_ASSERT_EQUAL(1, obd::nextPidGroup(pids, 8, 0, 1, out));   // grouping off

  const uint8_t unknown[] = {0x0C, 0x90, 0x0D};  // 0x90: length not known
  TEST_ASSERT_EQUAL(1, obd::nextPidGroup(unknown, 3, 0, 6, out));  // stops before 0x90
  TEST_ASSERT_EQUAL(1, obd::nextPidGroup(unknown, 3, 1, 6, out));  // 0x90 alone
  TEST_ASSERT_EQUAL_HEX8(0x90, out[0]);
  TEST_ASSERT_EQUAL(2, obd::nextPidGroup(unknown, 3, 2, 6, out));  // 0D, 0C
  TEST_ASSERT_EQUAL(0, obd::nextPidGroup(unknown, 0, 0, 6, out));
}

void test_count_mode01_values() {
  // Answer to 07 01 0C 0D 0B 05 42 10, as the Golf sent it (2026-12-06).
  const uint8_t six[] = {0x41, 0x0C, 0x10, 0x3A, 0x0D, 0x00, 0x0B, 0x70,
                         0x05, 0x43, 0x42, 0x39, 0x72, 0x10, 0x05, 0x74};
  TEST_ASSERT_EQUAL(6, obd::countMode01Values(six, sizeof(six)));
  const uint8_t one[] = {0x41, 0x0C, 0x10, 0x3A};  // only the first PID answered
  TEST_ASSERT_EQUAL(1, obd::countMode01Values(one, sizeof(one)));
  const uint8_t negative[] = {0x7F, 0x01, 0x12};
  TEST_ASSERT_EQUAL(0, obd::countMode01Values(negative, sizeof(negative)));
  const uint8_t vin[] = {0x49, 0x02, 0x01};
  TEST_ASSERT_EQUAL(0, obd::countMode01Values(vin, sizeof(vin)));
}

void test_isotp_reassembly() {
  obd::IsoTpRx rx;
  const uint8_t sf[] = {0x04, 0x41, 0x0C, 0x10, 0x3A, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_TRUE(rx.feed(sf, 8));
  TEST_ASSERT_EQUAL(4, rx.length());
  TEST_ASSERT_EQUAL_HEX8(0x0C, rx.data()[1]);

  const uint8_t ff[] = {0x10, 0x10, 0x41, 0x0C, 0x10, 0x3A, 0x0D, 0x00};
  const uint8_t cf1[] = {0x21, 0x0B, 0x70, 0x05, 0x43, 0x42, 0x39, 0x72};
  const uint8_t cf2[] = {0x22, 0x10, 0x05, 0x74, 0xAA, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_FALSE(rx.feed(ff, 8));
  TEST_ASSERT_FALSE(rx.feed(cf1, 8));
  TEST_ASSERT_TRUE(rx.feed(cf2, 8));
  TEST_ASSERT_EQUAL(16, rx.length());
  TEST_ASSERT_EQUAL(6, obd::countMode01Values(rx.data(), rx.length()));

  TEST_ASSERT_FALSE(rx.feed(ff, 8));
  TEST_ASSERT_FALSE(rx.feed(cf2, 8));  // 0x21 lost: message dropped
  TEST_ASSERT_FALSE(rx.feed(cf1, 8));  // nothing pending any more
}

void test_response_ids() {
  TEST_ASSERT_FALSE(obd::isResponseId(0x7E7, false));
  TEST_ASSERT_TRUE(obd::isResponseId(0x7E8, false));
  TEST_ASSERT_TRUE(obd::isResponseId(0x7EF, false));
  TEST_ASSERT_FALSE(obd::isResponseId(0x7F0, false));
  TEST_ASSERT_FALSE(obd::isResponseId(0x7E8, true));
  TEST_ASSERT_FALSE(obd::isResponseId(0x17F00010, true));
}

void test_first_frame() {
  // VIN: first frame, 20 bytes: 49 02 01 + 17 characters.
  const uint8_t ff[] = {0x10, 0x14, 0x49, 0x02, 0x01, 'W', 'V', 'W'};
  TEST_ASSERT_TRUE(obd::isFirstFrame(0x7E8, false, 8, ff));
  TEST_ASSERT_FALSE(obd::isFirstFrame(0x7DF, false, 8, ff));  // not a response
  TEST_ASSERT_FALSE(obd::isFirstFrame(0x7E8, true, 8, ff));
  TEST_ASSERT_FALSE(obd::isFirstFrame(0x7E8, false, 1, ff));
  const uint8_t sf[] = {0x04, 0x41, 0x0C, 0x0C, 0x80, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_FALSE(obd::isFirstFrame(0x7E8, false, 8, sf));
  const uint8_t cf[] = {0x21, 'W', 'Z', 'Z', 'Z', 'A', 'U', 'Z'};
  TEST_ASSERT_FALSE(obd::isFirstFrame(0x7E8, false, 8, cf));
}

void test_flow_control() {
  TEST_ASSERT_EQUAL_HEX32(0x7E0, obd::flowControlId(0x7E8));
  TEST_ASSERT_EQUAL_HEX32(0x7E7, obd::flowControlId(0x7EF));
  uint8_t data[8];
  obd::buildFlowControl(data);
  const uint8_t expected[] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, data, 8);
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_whitelist);
  RUN_TEST(test_request_frame);
  RUN_TEST(test_multi_pid_request);
  RUN_TEST(test_mode01_data_lengths);
  RUN_TEST(test_next_pid_group);
  RUN_TEST(test_count_mode01_values);
  RUN_TEST(test_isotp_reassembly);
  RUN_TEST(test_response_ids);
  RUN_TEST(test_first_frame);
  RUN_TEST(test_flow_control);
  return UNITY_END();
}
