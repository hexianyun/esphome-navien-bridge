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

  void request_insert(uint32_t now_ms) {
    if (state_ == InsertState::INSERTING || state_ == InsertState::INSERTED)
      return;
    state_ = InsertState::INSERTING;
    insert_start_ms_ = now_ms;
    fault_reason_ = "";
  }
  void request_bypass() {
    state_ = InsertState::BYPASS;
    fault_reason_ = "";
  }
  // last_valid_* are ms timestamps of last checksum-valid frame per
  // segment (0 = never). Returns true if state changed.
  bool update(uint32_t now_ms, uint32_t last_valid_a, uint32_t last_valid_b,
              uint32_t bad_streak_a, uint32_t bad_streak_b) {
    switch (state_) {
      case InsertState::INSERTING: {
        bool fresh_a = last_valid_a != 0 && (int32_t) (last_valid_a - insert_start_ms_) >= 0;
        bool fresh_b = last_valid_b != 0 && (int32_t) (last_valid_b - insert_start_ms_) >= 0;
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
  const char *fault_reason_ = "";
};

}  // namespace navien_bus
}  // namespace esphome
