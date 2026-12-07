// pandad's Ioniq 6 standby frames (adas_standby.h): the file format card writes and the HKG CAN-FD checksum.
// The reference frames are card's own sendcan from route 2d2 (opendbc packer, accepted by the car).
#include <sstream>
#include <string>
#include <vector>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/adas_standby.h"

using adas_standby::Tx;

static std::vector<uint8_t> unhex(const std::string &h) {
  std::vector<uint8_t> d;
  for (size_t i = 0; i < h.size(); i += 2) {
    d.push_back(uint8_t(std::stoul(h.substr(i, 2), nullptr, 16)));
  }
  return d;
}

static void check_crc(uint32_t addr, const std::string &hex) {
  const auto d = unhex(hex);
  CHECK(adas_standby::checksum(addr, d) == uint16_t(d[0] | d[1] << 8));
}

static void test_checksum_matches_car_frames() {
  check_crc(0x1a0, "721092002075640000000002ff080000fff33f0a320000000000000000000000");  // 32 bytes
  check_crc(0x160, "3fef920100000002fffc090000000000");                                  // 16
  check_crc(0x12a, "c3d62402400008000000000000640000");
  check_crc(0x1e0, "7c303a00000000000000000000000000");
  check_crc(0x1ea, "4d273a1c0000000000000000000000ff000000000000000000000000000f0f00");
  check_crc(0x1da, "e032022200410000000000000000000000000000000000000000000000000000");
  check_crc(0x200, "c7a13ae13a000000");  // 8
  check_crc(0x345, "be4d0e1500000000");
}

static void test_parse_and_advance() {
  std::istringstream in("safety 28 27 1 0\n"
                        "tx 1 416 2 721092002075640000000002ff080000fff33f0a320000000000000000000000\n"
                        "tx 1 474 100 e032022200410000000000000000000000000000000000000000000000000000\n");
  std::array<uint32_t, 4> safety{};
  std::vector<Tx> txs;
  CHECK(adas_standby::parse(in, safety, txs));
  CHECK(safety[0] == 28 && safety[1] == 27 && safety[2] == 1 && safety[3] == 0);
  CHECK(txs.size() == 2);
  CHECK(txs[0].bus == 1 && txs[0].address == 0x1a0 && txs[0].period == 2 && txs[0].dat.size() == 32);
  CHECK(txs[0].counter == 0x92);
  CHECK(txs[1].period == 100);

  Tx &t = txs[0];
  t.counter = 0xff;  // wraps
  adas_standby::advance(t);
  CHECK(t.counter == 0 && t.dat[2] == 0);
  CHECK(adas_standby::checksum(t.address, t.dat) == uint16_t(t.dat[0] | t.dat[1] << 8));
  adas_standby::advance(t);
  CHECK(t.dat[2] == 1);
  // only bytes 0-2 change
  const auto ref = unhex("721092002075640000000002ff080000fff33f0a320000000000000000000000");
  CHECK(std::vector<uint8_t>(t.dat.begin() + 3, t.dat.end()) == std::vector<uint8_t>(ref.begin() + 3, ref.end()));
}

static void test_parse_rejects() {
  std::array<uint32_t, 4> safety{};
  std::vector<Tx> txs;
  const char *bad[] = {
    "",                                     // empty flag file: switch-off only
    "safety 28 27 1 0\n",                   // no frames
    "tx 1 416 2 721092\n",                  // no safety line
    "safety 28 27 1 0\ntx 1 416 2 72109\n",       // odd hex
    "safety 28 27 1 0\ntx 1 416 2 7210zz\n",      // not hex
    "safety 28 27 1 0\ntx 1 416 0 721092\n",      // period 0
    "safety 28 27 1 0\ntx 1 1840 2 721092\n",     // diagnostic address (0x730)
    "safety 28 27 1 0\ntx 5 416 2 721092\n",      // bus
    "safety 28 27\ntx 1 416 2 721092\n",          // short safety line
  };
  for (const char *b : bad) {
    std::istringstream in(b);
    CHECK(!adas_standby::parse(in, safety, txs));
  }
}

int main() {
  return run_native_test([] {
    test_checksum_matches_car_frames();
    test_parse_and_advance();
    test_parse_rejects();
  });
}
