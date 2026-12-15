#pragma once
// Pure protocol codec, no ESPHome/ESP-IDF dependency, so host regression
// tests (tests/test_protocol.cpp) exercise the exact production code.
//
// Frame: sync ~1000us low + ~1000us high, 20 bits MSB first, ~219.5us/bit,
// low=1 / high=0. Layout [Cmd 4][Checksum 4][fixed 0x3][Data 8].
// Checksum = (Cmd + (Data>>4) + (Data&0xF)) & 0xF (known exception AB300).
#include <cmath>
#include <cstdint>
#include <vector>

namespace esphome {
namespace navien_bus {

static const float BIT_US = 219.5f;
static const uint32_t SYNC_US = 1000;
static const uint32_t FRAME_VALUE_OFF = 0xCA3FF;
static const uint32_t FRAME_VALUE_KEEPALIVE = 0xB13AC;

struct Run {
  bool low;      // bus level: true = pulled low (bit value 1)
  uint32_t dur;  // microseconds
};

struct DecodedFrame {
  bool ok = false;
  bool checksum_ok = false;
  uint32_t value = 0;
  uint8_t cmd = 0;
  uint8_t data = 0;
  bool is_setpoint = false;
  int setpoint_temp = -1;
  bool alt_encoding = false;
};

inline uint8_t frame_checksum(uint8_t cmd, uint8_t data) {
  return (uint8_t) ((cmd + (data >> 4) + (data & 0xF)) & 0xF);
}

inline uint32_t make_setpoint_frame(int temp_c) {
  uint8_t data = (uint8_t) temp_c;  // direct encoding, confirmed 40..80 sweep
  uint8_t chk = frame_checksum(0xB, data);
  return (0xBu << 16) | ((uint32_t) chk << 12) | (0x3u << 8) | data;
}

// Decode one frame whose sync-low run is runs[start], by sampling each bit
// at its centre on the time grid anchored at the sync start. Run-length
// counting with a max-run cutoff is NOT used: CA3FF ends in ten 1 bits
// (2195us continuous low) and a trailing 0 merges into idle-high; both are
// handled because level is looked up by absolute time, and time beyond the
// last recorded run is idle-high.
inline bool decode_at(const std::vector<Run> &runs, size_t start, DecodedFrame &out) {
  if (start + 1 >= runs.size())
    return false;
  if (!runs[start].low || runs[start].dur < 500 || runs[start].dur > 1600)
    return false;
  if (runs[start + 1].low)
    return false;
  // Absolute start time of each run from `start`, and total covered time.
  std::vector<uint32_t> t0;
  uint32_t acc = 0;
  for (size_t i = start; i < runs.size(); i++) {
    t0.push_back(acc);
    acc += runs[i].dur;
  }
  auto level_at = [&](float t) -> bool {  // true = bus low
    if (t >= (float) acc)
      return false;  // beyond recorded runs: idle high
    size_t lo = 0, hi = t0.size();
    while (lo + 1 < hi) {
      size_t mid = (lo + hi) / 2;
      if ((float) t0[mid] <= t)
        lo = mid;
      else
        hi = mid;
    }
    return runs[start + lo].low;
  };
  // Sync-high must actually be high at its centre; data starts at 2000us.
  if (level_at(SYNC_US + SYNC_US / 2.0f))
    return false;
  uint32_t v = 0;
  for (int i = 0; i < 20; i++) {
    float tc = 2.0f * SYNC_US + (i + 0.5f) * BIT_US;
    v = (v << 1) | (level_at(tc) ? 1u : 0u);
  }
  out.value = v;
  out.cmd = (v >> 16) & 0xF;
  out.data = v & 0xFF;
  uint8_t chk = (v >> 12) & 0xF;
  uint8_t fixed = (v >> 8) & 0xF;
  out.ok = (fixed == 0x3);
  out.checksum_ok = (frame_checksum(out.cmd, out.data) == chk);
  out.is_setpoint = false;
  out.setpoint_temp = -1;
  out.alt_encoding = false;
  if (out.ok && out.cmd == 0xB && out.value != FRAME_VALUE_KEEPALIVE) {
    if (out.data >= 40 && out.data <= 80) {
      out.is_setpoint = true;
      out.setpoint_temp = out.data;
    } else if (out.data == 0x96 || out.data == 0x97) {
      // Only alt-encoding values actually captured (45C=BA396, 46C=BB397).
      // The general Data=temp+105 rule is unproven and would misclassify
      // the B13AC keep-alive (0xAC-105=67) as a 67C setpoint.
      out.is_setpoint = true;
      out.setpoint_temp = out.data - 105;
      out.alt_encoding = true;
    }
  }
  return true;
}

inline DecodedFrame decode_burst(const std::vector<Run> &runs) {
  DecodedFrame f;
  for (size_t i = 0; i + 1 < runs.size(); i++) {
    if (decode_at(runs, i, f) && f.ok)
      return f;
  }
  return DecodedFrame{};
}

inline std::vector<DecodedFrame> decode_all(const std::vector<Run> &runs) {
  std::vector<DecodedFrame> out;
  for (size_t i = 0; i + 1 < runs.size(); i++) {
    DecodedFrame f;
    if (decode_at(runs, i, f) && f.ok)
      out.push_back(f);
  }
  return out;
}

inline std::vector<Run> synthesize_frame(uint32_t value20) {
  std::vector<Run> runs;
  auto push = [&runs](bool low, uint32_t dur) {
    if (!runs.empty() && runs.back().low == low)
      runs.back().dur += dur;
    else
      runs.push_back({low, dur});
  };
  push(true, SYNC_US);
  push(false, SYNC_US);
  for (int i = 0; i < 20; i++) {
    int bit = (value20 >> (19 - i)) & 1;
    uint32_t t0 = (uint32_t) std::lround(i * BIT_US);
    uint32_t t1 = (uint32_t) std::lround((i + 1) * BIT_US);
    push(bit == 1, t1 - t0);
  }
  return runs;
}

}  // namespace navien_bus
}  // namespace esphome
