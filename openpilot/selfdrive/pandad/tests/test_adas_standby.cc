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

// same encoding as panda tests/test_adas_hold.py upload(), which runs it through the firmware
static void test_hold_commands() {
  std::istringstream in("safety 28 149 1024 2\n"
                        "tx 1 416 2 7bd70000207564000000000200080000fff33f0a320000000000000000000000\n"
                        "tx 1 512 5 677600e13a000000\n");
  std::array<uint32_t, 4> safety{};
  std::vector<Tx> txs;
  CHECK(adas_standby::parse(in, safety, txs));
  const auto cmds = adas_standby::hold_commands(txs, 90);
  // clear, (header, period, len/2 data) per slot incl. the tester present, arm
  CHECK(cmds.size() == 1 + (2 + 16) + (2 + 4) + (2 + 4) + 1);
  CHECK(cmds.front().request == adas_standby::HOLD_CLEAR);
  CHECK(cmds.back().request == adas_standby::HOLD_ARM && cmds.back().param1 == 90);
  CHECK(cmds[1].request == adas_standby::HOLD_HEADER && cmds[1].param1 == 0x1a0 &&
        cmds[1].param2 == (1 << 14 | 1 << 13 | 32));
  CHECK(cmds[2].request == adas_standby::HOLD_PERIOD && cmds[2].param1 == 0 && cmds[2].param2 == 20);
  CHECK(cmds[3].request == adas_standby::HOLD_DATA && cmds[3].param1 == 0 && cmds[3].param2 == (0xd7 << 8 | 0x7b));
  CHECK(cmds[4].param1 == 2 && cmds[4].param2 == (0x00 << 8 | 0x00));
  const auto &h2 = cmds[1 + 18];  // slot 1: 0x200, 50 ms
  CHECK(h2.request == adas_standby::HOLD_HEADER && h2.param1 == (1 << 11 | 0x200) && h2.param2 == (1 << 14 | 1 << 13 | 8));
  CHECK(cmds[1 + 18 + 1].param2 == 50);
  const auto &tp = cmds[1 + 18 + 6];  // slot 2: tester present, no counter/CRC, 1 s
  CHECK(tp.request == adas_standby::HOLD_HEADER && tp.param1 == (2 << 11 | 0x730) && tp.param2 == (1 << 14 | 8));
  CHECK(cmds[1 + 18 + 6 + 1].param2 == 1000);
  CHECK(cmds[1 + 18 + 6 + 2].param2 == (0x3e << 8 | 0x02));

  std::vector<Tx> many(12, txs[1]);  // 12 + tester present > 12 panda slots
  CHECK(adas_standby::hold_commands(many, 90).empty());
}

int main() {
  return run_native_test([] {
    test_hold_commands();
    test_checksum_matches_car_frames();
    test_parse_and_advance();
    test_parse_rejects();
  });
}
