#pragma once
// Train assembly from sampled edges. Pure logic (no ESPHome deps) so host
// tests drive the production receive path edge by edge.
//
// End-of-train rule: a train ends only when (a) the line is idle-high and
// the full frame window (sync 2ms + 20 bits) has elapsed since the last
// sync-low start, or (b) idle-high exceeds 3ms. A long high run inside a
// frame (2319us seen in capture-3) must never split a frame: 1600us idle
// timeouts are explicitly not used.
#include <cstdint>
#include <vector>
#include "navien_protocol.h"

namespace esphome {
namespace navien_bus {

class Framer {
 public:
  // Feed one sampled edge. t_us is the sampler timestamp of the edge
  // (not processing time); pin_high is the pin level after the edge
  // (pin HIGH = bus LOW through the PC817 receiver).
  void feed_edge(uint32_t t_us, bool pin_high) {
    if (!started_) {
      started_ = true;
      cur_pin_high_ = pin_high;
      cur_run_start_ = t_us;
      return;
    }
    uint32_t dur = t_us - cur_run_start_;  // uint32 wrap-safe
    bool closed_bus_low = cur_pin_high_;
    uint32_t closed_start = cur_run_start_;
    cur_pin_high_ = pin_high;
    cur_run_start_ = t_us;
    if (dur > 0)
      push_run(closed_bus_low, dur, closed_start);
  }

  // Poll with current time; returns true and fills `out` when a train is
  // complete. Safe under loop backlog: decisions use edge timestamps.
  bool poll(uint32_t now_us, std::vector<Run> &out) {
    if (runs_.empty() || cur_pin_high_)
      return false;  // nothing collected, or line currently pulled low
    // Timestamp consistency: a poll time earlier than the last edge
    // (sampler wrote a newer edge after the caller snapshot) must never
    // produce a huge unsigned idle and emit an incomplete frame.
    if ((int32_t) (now_us - cur_run_start_) < 0)
      return false;
    uint32_t idle = now_us - cur_run_start_;
    if (idle > 60000000u)
      return false;  // implausible; wait for consistent snapshot
    bool frame_window_done =
        have_sync_ && (uint32_t) (now_us - last_sync_start_) >= 6600;
    if (!frame_window_done && idle <= 3000)
      return false;
    out = runs_;
    out.push_back({false, idle});  // close trailing idle-high run
    runs_.clear();
    have_sync_ = false;
    overflow_ = false;
    return true;
  }

  bool overflowed() const { return overflow_; }
  // Use the same full uptime snapshot as poll(). Only the short edge age
  // is computed modulo 2^32 us. A successful poll limits it to 60 s.
  uint64_t last_edge_ms(uint64_t now_us) const {
    const uint32_t age_us = static_cast<uint32_t>(now_us) - cur_run_start_;
    return (now_us - age_us) / 1000;
  }
  void reset() {
    runs_.clear();
    have_sync_ = false;
    overflow_ = false;
    started_ = false;
    cur_pin_high_ = false;
    cur_run_start_ = 0;
    last_sync_start_ = 0;
    resync_ = false;
  }
  // Re-seed after reset with the current pin level so the next edge
  // closes a run of known level/duration instead of resurrecting state.
  void seed(uint32_t t_us, bool pin_high) {
    reset();
    started_ = true;
    cur_pin_high_ = pin_high;
    cur_run_start_ = t_us;
    resync_ = true;  // discard everything until a real inter-frame gap
  }
  size_t size() const { return runs_.size(); }

 private:
  void push_run(bool bus_low, uint32_t dur, uint32_t start_us) {
    if (resync_) {
      // A partial frame straddling the seed moment must never be decoded:
      // only a >=2ms idle-high gap (inter-frame is ~193ms; sync-high is
      // 1ms) proves we are between frames.
      if (!bus_low && dur >= 2000)
        resync_ = false;
      return;
    }
    if (bus_low && dur >= 500 && dur <= 1600) {
      last_sync_start_ = start_us;
      have_sync_ = true;
    }
    runs_.push_back({bus_low, dur});
    if (runs_.size() > 512) {  // runaway protection
      runs_.clear();
      have_sync_ = false;
      overflow_ = true;
    }
  }
  std::vector<Run> runs_;
  bool started_ = false;
  bool cur_pin_high_ = false;
  uint32_t cur_run_start_ = 0;
  uint32_t last_sync_start_ = 0;
  bool have_sync_ = false;
  bool overflow_ = false;
  bool resync_ = false;
};

}  // namespace navien_bus
}  // namespace esphome
