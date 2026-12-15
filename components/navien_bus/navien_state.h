#pragma once
// Insert/fault state machine. Pure logic for host tests.
//
// Bypass -> (manual request) -> Inserting: relays energised, must see a
// fresh checksum-valid frame on BOTH segments after the insert start
// within the window; bypass-era history never counts.
// Inserting -> Inserted on both-fresh; -> Fault on window expiry.
// Inserted -> Fault on either segment silent >10s or checksum streak.
// Fault: relays released, latched; only a new manual request retries.
// Any state -> Bypass on manual exit.
#include <cstdint>

namespace esphome {
namespace navien_bus {

enum class InsertState { BYPASS, INSERTING, INSERTED, FAULT };

class InsertMachine {
 public:
  static const uint32_t INSERT_WINDOW_MS = 5000;
  static const uint32_t SILENCE_MS = 10000;
  static const uint32_t BAD_STREAK_LIMIT = 25;

  InsertState state() const { return state_; }
  bool relays_on() const {
    return state_ == InsertState::INSERTING || state_ == InsertState::INSERTED;
  }
  const char *fault_reason() const { return fault_reason_; }

  void request_insert(uint32_t now_ms, uint32_t ok_a = 0, uint32_t ok_b = 0) {
    if (state_ == InsertState::INSERTING || state_ == InsertState::INSERTED)
      return;
    state_ = InsertState::INSERTING;
    insert_start_ms_ = now_ms;
    base_ok_a_ = ok_a;  // fresh = valid-frame counter advanced past this
    base_ok_b_ = ok_b;
    first_a_ms_ = 0;
    first_b_ms_ = 0;
    fault_reason_ = "";
  }
  void request_bypass() {
    state_ = InsertState::BYPASS;
    fault_reason_ = "";
  }
  // last_valid_* are ms timestamps of last checksum-valid frame per
  // segment (0 = never). Returns true if state changed.
  bool update(uint32_t now_ms, uint32_t last_valid_a, uint32_t last_valid_b,
              uint32_t bad_streak_a, uint32_t bad_streak_b,
              uint32_t ok_a = 0, uint32_t ok_b = 0,
              uint32_t first_a = 0, uint32_t first_b = 0) {
    switch (state_) {
      case InsertState::INSERTING: {
        // Window expiry is judged FIRST: frames arriving after the
        // window never confirm insertion, however fresh they look.
        // Freshness is judged by the frames' own timestamps against the
        // window, not by when update() happens to run: a delayed check
        // (loop block) must not reject frames that arrived in-window,
        // and frames after the window never confirm.
        // Latch first in-window sighting per segment; later frames
        // overwriting last_valid must not erase it. Callers also pass
        // first-valid timestamps latched at receive time (see cpp), so
        // a delayed update still sees the true first frame time.
        uint32_t cand_a = first_a ? first_a : last_valid_a;
        uint32_t cand_b = first_b ? first_b : last_valid_b;
        if (first_a_ms_ == 0 && ok_a > base_ok_a_ &&
            (int32_t) (cand_a - insert_start_ms_) > 0 &&
            (uint32_t) (cand_a - insert_start_ms_) <= INSERT_WINDOW_MS)
          first_a_ms_ = cand_a;
        if (first_b_ms_ == 0 && ok_b > base_ok_b_ &&
            (int32_t) (cand_b - insert_start_ms_) > 0 &&
            (uint32_t) (cand_b - insert_start_ms_) <= INSERT_WINDOW_MS)
          first_b_ms_ = cand_b;
        bool fresh_a = first_a_ms_ != 0;
        bool fresh_b = first_b_ms_ != 0;
        if (fresh_a && fresh_b) {
          state_ = InsertState::INSERTED;
          return true;
        }
        if ((uint32_t) (now_ms - insert_start_ms_) > INSERT_WINDOW_MS) {
          state_ = InsertState::FAULT;
          fault_reason_ = !fresh_a ? "insert: board segment no fresh frame"
                                   : "insert: thermostat segment no fresh frame";
          return true;
        }
        return false;
      }
      case InsertState::INSERTED: {
        const char *fault = nullptr;
        if (last_valid_a == 0 || (uint32_t) (now_ms - last_valid_a) > SILENCE_MS)
          fault = "board segment silent";
        else if (last_valid_b == 0 || (uint32_t) (now_ms - last_valid_b) > SILENCE_MS)
          fault = "thermostat segment silent";
        else if (bad_streak_a >= BAD_STREAK_LIMIT)
          fault = "board segment checksum errors";
        else if (bad_streak_b >= BAD_STREAK_LIMIT)
          fault = "thermostat segment checksum errors";
        if (fault) {
          state_ = InsertState::FAULT;
          fault_reason_ = fault;
          return true;
        }
        return false;
      }
      default:
        return false;
    }
  }

 private:
  InsertState state_ = InsertState::BYPASS;
  uint32_t insert_start_ms_ = 0;
  uint32_t base_ok_a_ = 0, base_ok_b_ = 0;
  uint32_t first_a_ms_ = 0, first_b_ms_ = 0;
  const char *fault_reason_ = "";
};

}  // namespace navien_bus
}  // namespace esphome
