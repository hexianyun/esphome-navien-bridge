#pragma once
// Navien NR-15S two-wire bus MITM bridge (ESP32-S3 + PC817 + 2ch relay).
//
// Protocol (reverse engineered 2026-12-03/04, see navien-note.md):
//   Idle high (22 V). Frame = sync ~1000us low + ~1000us high, then 20 bits,
//   ~219.5us/bit, MSB first, low=1 / high=0.
//   Layout: [Cmd 4][Checksum 4][fixed 0x3][Data 8]
//   Checksum = (Cmd + (Data>>4) + (Data&0xF)) & 0xF   (known exception: AB300)
//   Cmd=0x0 board frame: Data = current water temp in degC (direct).
//   Cmd=0xB thermostat setpoint frame: Data = setpoint degC (direct, 40..80),
//     alt encoding seen once: Data = setpoint + 105 (0x96=45C, 0x97=46C).
//   B13AC = thermostat keep-alive while ON. CA3FF = thermostat OFF frame.
//   Cycle ~200.26ms: board frame (A slot), thermostat frame (B slot) ~6.66ms later.
//
// Architecture: store-and-forward. Each segment is received through a PC817
// (RX), bursts are decoded, then re-emitted through a PC817 pull-down (TX) on
// the other segment. Bursts that do not need modification are re-emitted with
// their original run timings, bit-exact. Only two interventions exist:
//   - remote setpoint override: rewrite a setpoint frame's Data + checksum.
//   - remote power off: replace thermostat bursts with the CA3FF frame.
// Relays (NC = direct thermostat<->boiler) provide the hardware fail-safe:
// module unpowered or crashed = original system. Firmware additionally drops
// to bypass by itself if bus traffic disappears while inserted.

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/number/number.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <atomic>
#include "navien_protocol.h"
#include "navien_framer.h"
#include "navien_state.h"

namespace esphome {
namespace navien_bus {

class NavienBus : public PollingComponent {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_rx_a_pin(GPIOPin *p) { rx_a_pin_ = p; }
  void set_tx_a_pin(GPIOPin *p) { tx_a_pin_ = p; }
  void set_rx_b_pin(GPIOPin *p) { rx_b_pin_ = p; }
  void set_tx_b_pin(GPIOPin *p) { tx_b_pin_ = p; }
  void set_relay1_pin(GPIOPin *p) { relay1_pin_ = p; }
  void set_relay2_pin(GPIOPin *p) { relay2_pin_ = p; }
  void set_auto_insert(bool v) { auto_insert_ = v; }

  void set_water_sensor(sensor::Sensor *s) { water_sensor_ = s; }
  void set_setpoint_sensor(sensor::Sensor *s) { setpoint_sensor_ = s; }
  void set_power_binary(binary_sensor::BinarySensor *b) { power_binary_ = b; }
  void set_burning_binary(binary_sensor::BinarySensor *b) { burning_binary_ = b; }
  void set_inserted_binary(binary_sensor::BinarySensor *b) { inserted_binary_ = b; }

  // control API (called by switch / number platforms)
  void set_override_enabled(bool en) { override_enabled_ = en; }
  bool get_override_enabled() const { return override_enabled_; }
  void set_override_temp(float t) { override_temp_ = t < 40.0f ? 40.0f : (t > 80.0f ? 80.0f : t); }
  float get_override_temp() const { return override_temp_; }
  void set_remote_power(bool on);
  bool get_remote_power() const { return remote_power_; }
  void set_inserted_request(bool ins);
  bool get_inserted() const { return machine_.state() == InsertState::INSERTED; }

 protected:
  // ---------- RX ----------
  struct Channel {
    gpio_num_t rx_gpio = GPIO_NUM_NC;
    gpio_num_t tx_gpio = GPIO_NUM_NC;
    // edge ring buffer (ISR -> loop)
    static const int EDGE_N = 2048;
    std::array<uint32_t, EDGE_N> edge_t{};
    std::array<uint8_t, EDGE_N> edge_lvl{};  // pin level after the edge
    std::atomic<uint32_t> edge_head{0};         // written by ISR
    std::atomic<uint32_t> edge_total{0};
    std::atomic<uint32_t> edge_overflow{0};
    uint8_t sample_lvl = 0;
    std::atomic<uint32_t> edge_tail{0};                  // read by loop
    Framer framer;
    // TX
    std::vector<Run> tx_runs;
    size_t tx_idx = 0;
    std::atomic<bool> tx_active{false};
    std::atomic<uint32_t> tx_gen{0};
    portMUX_TYPE tx_mux = portMUX_INITIALIZER_UNLOCKED;
    esp_timer_handle_t tx_timer = nullptr;
    // stats
    uint32_t last_frame_ms = 0;
    uint32_t last_valid_ms = 0;  // last checksum-ok frame on this segment
    uint32_t first_fresh_ms = 0;  // first valid frame after insert request
    uint32_t frames_ok = 0;
    uint32_t frames_bad = 0;
    uint32_t bad_streak = 0;
    uint32_t tx_dropped = 0;
  };
  std::array<Channel, 2> ch_;  // 0 = A (boiler side), 1 = B (thermostat side)

  GPIOPin *rx_a_pin_{nullptr}, *tx_a_pin_{nullptr};
  GPIOPin *rx_b_pin_{nullptr}, *tx_b_pin_{nullptr};
  GPIOPin *relay1_pin_{nullptr}, *relay2_pin_{nullptr};

  sensor::Sensor *water_sensor_{nullptr};
  sensor::Sensor *setpoint_sensor_{nullptr};
  binary_sensor::BinarySensor *power_binary_{nullptr};
  binary_sensor::BinarySensor *burning_binary_{nullptr};
  binary_sensor::BinarySensor *inserted_binary_{nullptr};

  bool auto_insert_{false};
  InsertMachine machine_;
  bool override_enabled_{false};
  float override_temp_{45.0f};
  bool remote_power_{true};

  // decoded state for HA entities
  float water_temp_{NAN};
  float effective_setpoint_{NAN};
  bool panel_on_{false};
  bool burning_{false};
  int burning_score_{0};
  uint32_t last_board_frame_ms_{0};
  uint32_t last_water_ms_{0};
  uint32_t last_panel_frame_ms_{0};
  uint32_t last_setpoint_ms_{0};
  uint32_t last_burning_ms_{0};
  uint32_t last_any_frame_ms_{0};

  static void IRAM_ATTR isr_(void *arg);
  static void sample_cb_(void *arg);
  esp_timer_handle_t sample_timer_ = nullptr;
  void emit_frame_(int c, const std::vector<Run> &burst_runs, uint32_t rx_time_ms);
  void on_frame_(int from_ch, const std::vector<Run> &runs, const DecodedFrame &f);
  bool tx_start_(int c, const std::vector<Run> &runs);
  void stop_tx_();
  void apply_machine_();
  static void tx_cb_(void *arg);
  bool tx_step_(int c);
  void note_traffic_(const DecodedFrame &f);
};

class NavienSwitch : public switch_::Switch, public Component {
 public:
  void setup() override;
  void set_hub(NavienBus *hub) { hub_ = hub; }
  void set_kind(int kind) { kind_ = kind; }  // 0=override 1=remote_power 2=inserted
  void dump_config() override;

 protected:
  void write_state(bool state) override;
  NavienBus *hub_{nullptr};
  int kind_{0};
};

class NavienNumber : public number::Number, public Component {
 public:
  void set_hub(NavienBus *hub) { hub_ = hub; }
  void dump_config() override;

 protected:
  void control(float value) override;
  NavienBus *hub_{nullptr};
};

}  // namespace navien_bus
}  // namespace esphome
