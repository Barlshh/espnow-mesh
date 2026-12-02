// Host-side tests for mesh_core.h:  pio test -e native
#include <unity.h>

#include "mesh_core.h"

using namespace mesh;

static const uint8_t A[6] = {0xAA, 0, 0, 0, 0, 1};
static const uint8_t B[6] = {0xBB, 0, 0, 0, 0, 2};
static const uint8_t C[6] = {0xCC, 0, 0, 0, 0, 3};

void setUp() {}
void tearDown() {}

void test_packet_is_67_bytes_and_validates() {
  Packet p;
  initPacket(p, MSG_DATA, A, NODE_DOOR);
  TEST_ASSERT_EQUAL(67, sizeof(Packet));
  TEST_ASSERT_TRUE(isValid((const uint8_t *)&p, sizeof(p)));
  TEST_ASSERT_FALSE(isValid((const uint8_t *)&p, sizeof(p) - 1));
  p.magic = 0;
  TEST_ASSERT_FALSE(isValid((const uint8_t *)&p, sizeof(p)));
}

void test_append_hop_records_path_and_stops_at_max() {
  Packet p;
  initPacket(p, MSG_DATA, A, NODE_DOOR);
  for (int i = 0; i < kMaxHops; i++) {
    uint8_t mac[6] = {0x10, 0, 0, 0, 0, (uint8_t)i};
    TEST_ASSERT_TRUE(appendHop(p, mac));
  }
  TEST_ASSERT_EQUAL(kMaxHops, p.hop_count);
  TEST_ASSERT_FALSE(appendHop(p, B));
  TEST_ASSERT_EQUAL(kMaxHops, p.hop_count);
}

void test_loop_detected_when_repeater_sees_itself() {
  Packet p;
  initPacket(p, MSG_DATA, A, NODE_DOOR);
  appendHop(p, B);
  TEST_ASSERT_TRUE(inHopChain(p, B));
  TEST_ASSERT_FALSE(inHopChain(p, C));
}

void test_best_parent_trades_signal_for_hops() {
  Candidate c[3] = {
      {{1}, -70, ROLE_HUB, 0, 6},      // score -70
      {{2}, -45, ROLE_REPEATER, 2, 6}, // score -65  <- best
      {{3}, -40, ROLE_REPEATER, 4, 6}, // score -80
  };
  TEST_ASSERT_EQUAL(1, pickBestParent(c, 3));
  TEST_ASSERT_EQUAL(-1, pickBestParent(c, 0));
}

void test_add_candidate_dedups_and_keeps_stronger() {
  Candidate list[2];
  int n = 0;
  Candidate weak = {{0xAA, 0, 0, 0, 0, 1}, -80, ROLE_HUB, 0, 1};
  Candidate strong = weak;
  strong.rssi = -50;
  n = addCandidate(list, n, 2, weak);
  n = addCandidate(list, n, 2, strong);
  TEST_ASSERT_EQUAL(1, n);
  TEST_ASSERT_EQUAL(-50, list[0].rssi);
}

void test_dedup_filter_window() {
  DedupFilter<4> f;
  TEST_ASSERT_FALSE(f.isDuplicate(A, 7, 1000));
  TEST_ASSERT_TRUE(f.isDuplicate(A, 7, 2000));   // same seq, inside window
  TEST_ASSERT_FALSE(f.isDuplicate(A, 8, 2100));  // new seq
  TEST_ASSERT_FALSE(f.isDuplicate(A, 8, 9000));  // same seq, window expired (node rebooted)
  TEST_ASSERT_FALSE(f.isDuplicate(B, 7, 9000));  // other node, same seq
}

void test_dedup_filter_evicts_oldest_when_full() {
  DedupFilter<2> f;
  f.isDuplicate(A, 1, 100);
  f.isDuplicate(B, 1, 200);
  f.isDuplicate(C, 1, 300);                       // evicts A
  TEST_ASSERT_TRUE(f.isDuplicate(B, 1, 400));
  TEST_ASSERT_FALSE(f.isDuplicate(A, 1, 500));    // A was forgotten
}

void test_parse_and_format_mac() {
  uint8_t m[6];
  TEST_ASSERT_TRUE(parseMac("AA:bb:0C:dd:EE:01", m));
  uint8_t expected[6] = {0xAA, 0xBB, 0x0C, 0xDD, 0xEE, 0x01};
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, m, 6);
  TEST_ASSERT_TRUE(parseMac("aa-bb-0c-dd-ee-01", m));
  TEST_ASSERT_FALSE(parseMac("AA:BB:CC:DD:EE", m));
  TEST_ASSERT_FALSE(parseMac("AA:BB:CC:DD:EE:0G", m));
  TEST_ASSERT_FALSE(parseMac("AA:BB:CC:DD:EE:01:", m));
  TEST_ASSERT_FALSE(parseMac(nullptr, m));

  char s[18];
  formatMac(expected, s);
  TEST_ASSERT_EQUAL_STRING("AA:BB:0C:DD:EE:01", s);
}

void test_parse_relay_command_is_strict() {
  uint8_t idx = 99;
  bool on = false;
  TEST_ASSERT_TRUE(parseRelayCommand("2", "1", idx, on));
  TEST_ASSERT_EQUAL(2, idx);
  TEST_ASSERT_TRUE(on);
  TEST_ASSERT_TRUE(parseRelayCommand("all", "0", idx, on));
  TEST_ASSERT_EQUAL(kRelayAll, idx);
  TEST_ASSERT_FALSE(on);
  TEST_ASSERT_FALSE(parseRelayCommand("abc", "1", idx, on)); // would be 0 with atoi
  TEST_ASSERT_FALSE(parseRelayCommand("266", "1", idx, on)); // would wrap to kRelayAll
  TEST_ASSERT_FALSE(parseRelayCommand("4", "1", idx, on));
  TEST_ASSERT_FALSE(parseRelayCommand("1", "", idx, on));    // missing "on" is not "off"
  TEST_ASSERT_FALSE(parseRelayCommand("1", "yes", idx, on));
  TEST_ASSERT_FALSE(parseRelayCommand(nullptr, "1", idx, on));
}

void test_rssi_quality() {
  TEST_ASSERT_EQUAL(100, rssiToQuality(-40));
  TEST_ASSERT_EQUAL(60, rssiToQuality(-70));
  TEST_ASSERT_EQUAL(0, rssiToQuality(-105));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_packet_is_67_bytes_and_validates);
  RUN_TEST(test_append_hop_records_path_and_stops_at_max);
  RUN_TEST(test_loop_detected_when_repeater_sees_itself);
  RUN_TEST(test_best_parent_trades_signal_for_hops);
  RUN_TEST(test_add_candidate_dedups_and_keeps_stronger);
  RUN_TEST(test_dedup_filter_window);
  RUN_TEST(test_dedup_filter_evicts_oldest_when_full);
  RUN_TEST(test_parse_and_format_mac);
  RUN_TEST(test_parse_relay_command_is_strict);
  RUN_TEST(test_rssi_quality);
  return UNITY_END();
}
