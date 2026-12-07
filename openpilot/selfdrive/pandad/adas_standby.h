#pragma once
// Ioniq 6 standby frames for pandad's AdasEarlyOff (pandad.cc): the /data/adas_early_off format and the HKG CAN-FD
// counter + checksum. Header only and free of panda/params code, so tests can build it alone.
#include <array>
#include <cstdint>
#include <istream>
#include <sstream>
#include <string>
#include <vector>

namespace adas_standby {

struct Tx {
  long bus;
  uint32_t address;
  uint32_t period;
  std::vector<uint8_t> dat;
  uint8_t counter;
};

// parsed /data/adas_early_off; false when it has no usable standby set (empty file: switch-off only)
inline bool parse(std::istream &in, std::array<uint32_t, 4> &safety, std::vector<Tx> &txs) {
  std::string line;
  bool have_safety = false;
  txs.clear();
  while (std::getline(in, line)) {
    std::istringstream ls(line);
    std::string kind;
    ls >> kind;
    if (kind == "safety") {
      have_safety = bool(ls >> safety[0] >> safety[1] >> safety[2] >> safety[3]);
    } else if (kind == "tx") {
      Tx t{};
      std::string hex;
      if (!(ls >> t.bus >> t.address >> t.period >> hex) || t.bus < 0 || t.bus > 2 || t.address >= 0x700 ||
          t.period == 0 || t.period > 1000 || hex.size() % 2 != 0 || hex.size() < 6 || hex.size() > 128) {
        return false;
      }
      const auto nib = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
      };
      for (size_t i = 0; i < hex.size(); i += 2) {
        const int hi = nib(hex[i]), lo = nib(hex[i + 1]);
        if (hi < 0 || lo < 0) {
          return false;
        }
        t.dat.push_back(uint8_t(hi << 4 | lo));
      }
      t.counter = t.dat[2];
      txs.push_back(std::move(t));
    }
  }
  return have_safety && !txs.empty();
}

inline uint16_t checksum(uint32_t address, const std::vector<uint8_t> &d) {
  static const std::array<uint16_t, 256> lut = [] {
    std::array<uint16_t, 256> t{};
    for (int i = 0; i < 256; i++) {
      uint16_t c = uint16_t(i << 8);
      for (int k = 0; k < 8; k++) {
        c = (c & 0x8000) ? uint16_t((c << 1) ^ 0x1021) : uint16_t(c << 1);
      }
      t[i] = c;
    }
    return t;
  }();
  uint16_t crc = 0;
  const auto step = [&crc](uint8_t b) { crc = uint16_t((crc << 8) ^ lut[((crc >> 8) ^ b) & 0xFF]); };
  for (size_t i = 2; i < d.size(); i++) {
    step(d[i]);
  }
  step(address & 0xFF);
  step((address >> 8) & 0xFF);
  switch (d.size()) {
    case 8: crc ^= 0x5F29; break;
    case 16: crc ^= 0x041D; break;
    case 24: crc ^= 0x819D; break;
    case 32: crc ^= 0x9F5B; break;
    default: break;
  }
  return crc;
}

// next frame of a template: counter + 1 in byte 2, CRC in bytes 0-1 (little endian)
inline void advance(Tx &t) {
  t.counter = uint8_t(t.counter + 1);
  t.dat[2] = t.counter;
  const uint16_t crc = checksum(t.address, t.dat);
  t.dat[0] = uint8_t(crc & 0xFF);
  t.dat[1] = uint8_t(crc >> 8);
}

// Panda hold through a comma reboot (panda board/adas_hold.h): control requests that upload the standby set plus the
// tester present and arm it. Empty when it does not fit the panda's slots.
struct HoldCmd {
  uint8_t request;
  uint16_t param1;
  uint16_t param2;
};

constexpr uint8_t HOLD_CLEAR = 0x9a, HOLD_HEADER = 0x9b, HOLD_PERIOD = 0x9c, HOLD_DATA = 0x9d, HOLD_ARM = 0x9e,
                  HOLD_STATUS = 0x9f;
constexpr size_t HOLD_SLOTS = 12;

inline std::vector<HoldCmd> hold_commands(const std::vector<Tx> &txs, uint16_t seconds) {
  std::vector<Tx> all = txs;
  Tx tp{};
  tp.bus = 1;
  tp.address = 0x730;
  tp.period = 100;  // 1 s in 10 ms frames, S3 is 5 s
  tp.dat = {0x02, 0x3e, 0x80, 0, 0, 0, 0, 0};
  all.push_back(tp);
  std::vector<HoldCmd> cmds;
  if (all.size() > HOLD_SLOTS) {
    return cmds;
  }
  cmds.push_back({HOLD_CLEAR, 0, 0});
  for (size_t slot = 0; slot < all.size(); slot++) {
    const Tx &t = all[slot];
    const bool hkg = t.address < 0x700;  // CAN-FD ADAS frames: counter + CRC; the UDS tester present as is
    cmds.push_back({HOLD_HEADER, uint16_t(slot << 11 | (t.address & 0x7FF)),
                    uint16_t(uint16_t(t.bus) << 14 | uint16_t(hkg) << 13 | t.dat.size())});
    cmds.push_back({HOLD_PERIOD, uint16_t(slot), uint16_t(t.period * 10)});
    for (size_t off = 0; off + 1 < t.dat.size(); off += 2) {
      cmds.push_back({HOLD_DATA, uint16_t(slot << 8 | off), uint16_t(t.dat[off] | t.dat[off + 1] << 8)});
    }
  }
  cmds.push_back({HOLD_ARM, seconds, 0});
  return cmds;
}

}  // namespace adas_standby
