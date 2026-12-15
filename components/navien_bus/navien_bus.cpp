#include "navien_bus.h"
#include "esphome/core/log.h"
#include "esphome/components/esp32/gpio.h"
#include <cmath>

namespace esphome {
namespace navien_bus {

static const char *const TAG = "navien_bus";

// ESPHome 2026: the base GPIOPin no longer exposes the pin number; the ESP32
// internal pin class does.
static gpio_num_t pin_num(GPIOPin *p) {
  return static_cast<esp32::ESP32InternalGPIOPin *>(p)->get_pin_num();
}

// ---------------------------------------------------------------------------
// ISR plumbing: one context per channel, shared by GPIO ISR and TX timer.
struct IsrCtx {
  NavienBus *bus;
  int ch;
};
static IsrCtx isr_ctx[2];

void IRAM_ATTR NavienBus::isr_(void *arg) {
  auto *ctx = (IsrCtx *) arg;
  NavienBus *bus = ctx->bus;
  Channel &c = bus->ch_[ctx->ch];
  if (c.tx_active)
    return;  // own transmission echo on this segment: ignore
  uint32_t t = (uint32_t) esp_timer_get_time();
  uint8_t lvl = (uint8_t) gpio_get_level(c.rx_gpio);
  uint32_t head = c.edge_head;
  uint32_t next = (head + 1) % Channel::EDGE_N;
  if (next == c.edge_tail)
    return;  // buffer full: drop
  c.edge_t[head] = t;
  c.edge_lvl[head] = lvl;
  c.edge_head = next;
}

void NavienBus::sample_cb_(void *arg) {
  auto *bus = (NavienBus *) arg;
  uint32_t t = (uint32_t) esp_timer_get_time();
  for (int i = 0; i < 2; i++) {
    Channel &c = bus->ch_[i];
    if (c.tx_active)
      continue;
    uint8_t lvl = (uint8_t) gpio_get_level(c.rx_gpio);
    if (lvl != c.sample_lvl) {
      c.sample_lvl = lvl;
      uint32_t head = c.edge_head;
      uint32_t next = (head + 1) % Channel::EDGE_N;
      if (next == c.edge_tail)
        continue;
      c.edge_t[head] = t;
      c.edge_lvl[head] = lvl;
      c.edge_head = next;
      c.edge_total++;
    }
  }
}

void NavienBus::setup() {
  gpio_num_t rx_gpios[2] = {pin_num(rx_a_pin_), pin_num(rx_b_pin_)};
  gpio_num_t tx_gpios[2] = {pin_num(tx_a_pin_), pin_num(tx_b_pin_)};
  gpio_num_t relay_gpios[2] = {pin_num(relay1_pin_), pin_num(relay2_pin_)};

  for (int i = 0; i < 2; i++) {
    Channel &c = ch_[i];
    c.rx_gpio = rx_gpios[i];
    c.tx_gpio = tx_gpios[i];

    gpio_config_t rx_cfg{};
    rx_cfg.pin_bit_mask = 1ULL << c.rx_gpio;
    rx_cfg.mode = GPIO_MODE_INPUT;
    rx_cfg.pull_up_en = GPIO_PULLUP_ENABLE;  // backup; board has external 10k
    gpio_config(&rx_cfg);

    gpio_config_t tx_cfg{};
    tx_cfg.pin_bit_mask = 1ULL << c.tx_gpio;
    tx_cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&tx_cfg);
    gpio_set_level(c.tx_gpio, 0);  // PC817 LED off = bus released

    c.cur_pin_high = gpio_get_level(c.rx_gpio) != 0;
    c.sample_lvl = c.cur_pin_high ? 1 : 0;
    c.cur_run_start = (uint32_t) esp_timer_get_time();

    isr_ctx[i] = {this, i};
    esp_timer_create_args_t targs{};
    targs.callback = &NavienBus::tx_cb_;
    targs.arg = &isr_ctx[i];
    targs.name = i == 0 ? "navien_tx_a" : "navien_tx_b";
    esp_timer_create(&targs, &c.tx_timer);
  }
  for (int i = 0; i < 2; i++) {
    gpio_config_t r_cfg{};
    r_cfg.pin_bit_mask = 1ULL << relay_gpios[i];
    r_cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&r_cfg);
    gpio_set_level(relay_gpios[i], 0);  // relays off = bypass (fail-safe)
  }

  // Polling sampler is the sole edge source (25us): GPIO ISR delivery
  // proved unreliable in this ESPHome build (edges stayed 0 on the bench),
  // and running both would double-count edges if the ISR ever fired.
  esp_timer_create_args_t sargs{};
  sargs.callback = &NavienBus::sample_cb_;
  sargs.arg = this;
  sargs.name = "navien_sample";
  esp_timer_create(&sargs, &sample_timer_);
  esp_timer_start_periodic(sample_timer_, 25);

  insert_requested_ = auto_insert_;
  ESP_LOGI(TAG, "setup done, auto_insert=%s", YESNO(auto_insert_));
}

void NavienBus::dump_config() {
  ESP_LOGCONFIG(TAG, "Navien NR-15S bus bridge");
  ESP_LOGCONFIG(TAG, "  RX A GPIO%d  TX A GPIO%d", (int) ch_[0].rx_gpio, (int) ch_[0].tx_gpio);
  ESP_LOGCONFIG(TAG, "  RX B GPIO%d  TX B GPIO%d", (int) ch_[1].rx_gpio, (int) ch_[1].tx_gpio);
}

// ---------------------------------------------------------------------------
// RX: edges -> runs -> trains -> frames.
// Pin level semantics: pin HIGH = bus LOW (PC817 receiver inverts).
void NavienBus::feed_edge_(int ci, uint32_t t, bool pin_high) {
  Channel &c = ch_[ci];
  uint32_t dur = t - c.cur_run_start;
  bool closed_bus_low = c.cur_pin_high;  // pin was HIGH during the closed run
  c.cur_pin_high = pin_high;
  c.cur_run_start = t;
  if (dur > 0)
    push_run_(ci, closed_bus_low, dur);
}

void NavienBus::push_run_(int ci, bool bus_low, uint32_t dur) {
  Channel &c = ch_[ci];
  if (c.runs.empty())
    c.train_start_us = (uint32_t) esp_timer_get_time() - dur;
  c.runs.push_back({bus_low, dur});
  if (c.runs.size() > 512) {  // runaway protection
    c.runs.clear();
    return;
  }
  if (dur > 3000 && !bus_low) {  // a long idle-high run just closed the train
    if (c.runs.size() > 2)
      emit_frame_(ci, c.runs);
    c.runs.clear();
  }
}

void NavienBus::emit_frame_(int ci, const std::vector<Run> &train) {
  Channel &c = ch_[ci];
  c.last_frame_ms = millis();
  if (!inserted_) {
    // Bypass: the thermostat-side channel hears the whole bus (the boiler-side
    // channel is disconnected by the relays). Decode for monitoring only.
    {
      static uint32_t last_dbg_ms = 0;
      uint32_t now_ms = millis();
      bool dbg = (now_ms - last_dbg_ms) > 2000;
      if (dbg) {
        last_dbg_ms = now_ms;
        std::string rs;
        for (auto &r : train) {
          char buf[24];
          snprintf(buf, sizeof(buf), "%s%u ", r.low ? "L" : "H", (unsigned) r.dur);
          rs += buf;
        }
        ESP_LOGI(TAG, "DBG train runs=%u: %s", (unsigned) train.size(), rs.c_str());
      }
      for (auto &f : decode_all(train)) {
        if (dbg)
          ESP_LOGI(TAG, "DBG frame %05X cmd=%X data=%u ok=%d chk=%d", (unsigned) f.value,
                   (unsigned) f.cmd, (unsigned) f.data, (int) f.ok, (int) f.checksum_ok);
        if (f.ok && (f.checksum_ok || f.value == 0xAB300)) {
          c.last_valid_ms = millis();
          c.bad_streak = 0;
          note_traffic_(f);
        }
      }
    }
    return;
  }
  DecodedFrame f = decode_burst(train);
  if (!f.ok || !(f.checksum_ok || f.value == 0xAB300)) {
    c.frames_bad++;
    c.bad_streak++;
    return;  // bad frames never refresh health or control state
  }
  c.frames_ok++;
  c.bad_streak = 0;
  c.last_valid_ms = millis();
  note_traffic_(f);
  on_frame_(ci, train, f);
}

void NavienBus::note_traffic_(const DecodedFrame &f) {
  uint32_t now = millis();
  last_any_frame_ms_ = now;
  if (f.cmd == 0x0 && f.checksum_ok) {
    water_temp_ = (float) f.data;
    last_board_frame_ms_ = now;
    if (burning_score_ > 0)
      burning_score_--;
  } else if (f.cmd == 0x4 || f.cmd == 0x5) {
    // Board status frames: Cmd family switches 0 -> 4/5 while the burner
    // heats (observed in the 2026-12-04 sweep). Provisional burning signal.
    last_board_frame_ms_ = now;
    if (burning_score_ < 10)
      burning_score_ += 2;
  }
  if (f.value == FRAME_VALUE_OFF) {
    panel_on_ = false;
    last_panel_frame_ms_ = now;
  } else if (f.cmd == 0xB) {
    panel_on_ = true;
    last_panel_frame_ms_ = now;
    if (f.is_setpoint && !override_enabled_ && remote_power_)
      effective_setpoint_ = (float) f.setpoint_temp;
  }
}

void NavienBus::on_frame_(int from_ch, const std::vector<Run> &runs, const DecodedFrame &f) {
  int to_ch = 1 - from_ch;
  if (from_ch == 0) {
    // Board -> thermostat: always verbatim.
    tx_start_(to_ch, runs);
    return;
  }
  // Thermostat -> board: the only direction we ever modify.
  if (!remote_power_) {
    tx_start_(to_ch, synthesize_frame(FRAME_VALUE_OFF));
    return;
  }
  if (override_enabled_ && f.is_setpoint && f.checksum_ok) {
    int t = (int) std::lround(override_temp_);
    tx_start_(to_ch, synthesize_frame(make_setpoint_frame(t)));
    effective_setpoint_ = (float) t;
    return;
  }
  tx_start_(to_ch, runs);
}

// ---------------------------------------------------------------------------
// TX engine: esp_timer one-shot chain playing a run list. Self-terminating:
// a hung CPU can never hold the bus down, and GPIO reset releases the bus.
void NavienBus::tx_start_(int ci, const std::vector<Run> &runs) {
  Channel &c = ch_[ci];
  if (runs.empty())
    return;
  if (c.tx_active) {
    c.tx_dropped++;
    ESP_LOGW(TAG, "TX ch%d busy, frame dropped (total %u)", ci, (unsigned) c.tx_dropped);
    return;
  }
  c.tx_runs.clear();
  for (auto &r : runs) {
    if (!c.tx_runs.empty() && c.tx_runs.back().low == r.low)
      c.tx_runs.back().dur += r.dur;
    else
      c.tx_runs.push_back(r);
  }
  // Trim leading/trailing released (high) runs: TX off is also bus-high, so
  // they carry no information and would only block the channel.
  while (c.tx_runs.size() > 1 && !c.tx_runs.front().low)
    c.tx_runs.erase(c.tx_runs.begin());
  while (c.tx_runs.size() > 1 && !c.tx_runs.back().low)
    c.tx_runs.pop_back();
  if (c.tx_runs.empty())
    return;
  c.tx_idx = 0;
  c.tx_active = true;
  tx_step_(ci);
}

void NavienBus::tx_cb_(void *arg) {
  auto *ctx = (IsrCtx *) arg;
  ctx->bus->tx_step_(ctx->ch);
}

void NavienBus::tx_step_(int ci) {
  Channel &c = ch_[ci];
  if (c.tx_idx >= c.tx_runs.size()) {
    gpio_set_level(c.tx_gpio, 0);
    c.tx_active = false;
    return;
  }
  const Run &r = c.tx_runs[c.tx_idx++];
  gpio_set_level(c.tx_gpio, r.low ? 1 : 0);  // LED on = pull bus low
  esp_timer_start_once(c.tx_timer, r.dur > 40 ? r.dur : 40);
}

// ---------------------------------------------------------------------------
void NavienBus::set_relays_(bool inserted) {
  inserted_ = inserted;
  gpio_set_level(pin_num(relay1_pin_), inserted ? 1 : 0);
  gpio_set_level(pin_num(relay2_pin_), inserted ? 1 : 0);
  if (inserted_binary_ != nullptr)
    inserted_binary_->publish_state(inserted);
  ESP_LOGI(TAG, "relays -> %s", inserted ? "INSERTED" : "BYPASS");
}

void NavienBus::set_inserted_request(bool ins) {
  insert_requested_ = ins;
  if (!ins)
    set_relays_(false);
  else
    fault_latched_ = false;  // manual retry clears a latched fault
}

void NavienBus::set_remote_power(bool on) {
  remote_power_ = on;
  ESP_LOGI(TAG, "remote power -> %s", ONOFF(on));
}

void NavienBus::loop() {
  PollingComponent::loop();  // drives update() on the 1s schedule
  uint32_t now_us = (uint32_t) esp_timer_get_time();
  for (int ci = 0; ci < 2; ci++) {
    Channel &c = ch_[ci];
    while (c.edge_tail != c.edge_head) {
      uint32_t t = c.edge_t[c.edge_tail];
      bool pin_high = c.edge_lvl[c.edge_tail] != 0;
      c.edge_tail = (c.edge_tail + 1) % Channel::EDGE_N;
      feed_edge_(ci, t, pin_high);
    }
    // If the line has been idle-high for >4ms, any collected runs form a
    // complete train (longest intra-frame run is ~3.2ms). Flush it so frames
    // are forwarded within a few ms instead of waiting for the next burst.
    // Early emit: once a full frame time (sync 2ms + 20 bits) has elapsed
    // since the train's first run and the line is idle-high, the frame is
    // complete; do not wait out the full idle confirmation. This trims
    // store-and-forward latency but does not eliminate it (see
    // docs/LATENCY.md).
    bool frame_time_done = inserted_ && !c.runs.empty() && !c.cur_pin_high &&
                           (uint32_t) (now_us - c.train_start_us) > 6600;
    if (!c.runs.empty() && !c.cur_pin_high &&
        (frame_time_done || (uint32_t) (now_us - c.cur_run_start) > 1600)) {
      std::vector<Run> train = c.runs;
      // Close the trailing idle-high run so a final 0 bit merged into idle
      // is present in the train (decoder also treats beyond-end as idle).
      train.push_back({false, (uint32_t) (now_us - c.cur_run_start)});
      c.runs.clear();
      emit_frame_(ci, train);
    }
  }
}

void NavienBus::update() {
  uint32_t now = millis();
  static uint32_t last_stat_ms = 0;
  if (now - last_stat_ms > 5000) {
    last_stat_ms = now;
    for (int ci = 0; ci < 2; ci++) {
      Channel &c = ch_[ci];
      ESP_LOGI(TAG, "STAT ch%d gpio=%d lvl=%d edges=%u runs=%u pin_high=%d ok=%u bad=%u txdrop=%u inserted=%d fault=%s", ci, (int) c.rx_gpio, (int) gpio_get_level(c.rx_gpio),
               (unsigned) c.edge_total, (unsigned) c.runs.size(), (int) c.cur_pin_high,
               (unsigned) c.frames_ok, (unsigned) c.frames_bad, (unsigned) c.tx_dropped, (int) inserted_, fault_reason_);
    }
  }
  // --- health / insertion management ---
  bool traffic = last_any_frame_ms_ != 0 && (now - last_any_frame_ms_) < 3000;
  if (traffic) {
    if (healthy_since_ms_ == 0)
      healthy_since_ms_ = now;
  } else {
    healthy_since_ms_ = 0;
  }
  bool healthy = healthy_since_ms_ != 0 && (now - healthy_since_ms_) > 3000;

  if (!inserted_ && insert_requested_ && healthy && !fault_latched_)
    set_relays_(true);
  if (inserted_) {
    const char *fault = nullptr;
    for (int ci = 0; ci < 2; ci++) {
      Channel &c = ch_[ci];
      if (c.last_valid_ms == 0 || (now - c.last_valid_ms) > 10000)
        fault = ci == 0 ? "board segment silent" : "thermostat segment silent";
      if (c.bad_streak >= 25)
        fault = ci == 0 ? "board segment checksum errors" : "thermostat segment checksum errors";
    }
    if (fault != nullptr) {
      ESP_LOGW(TAG, "%s while inserted -> dropping to bypass", fault);
      for (int ci = 0; ci < 2; ci++)
        gpio_set_level(ch_[ci].tx_gpio, 0);  // release TX before relays drop
      set_relays_(false);
      fault_latched_ = true;
      fault_reason_ = fault;
    }
  }

  // --- stale expiry: do not leave old temperatures standing in HA ---
  if (last_board_frame_ms_ != 0 && (now - last_board_frame_ms_) > 10000)
    water_temp_ = NAN;
  if (last_panel_frame_ms_ != 0 && (now - last_panel_frame_ms_) > 10000)
    effective_setpoint_ = NAN;

  // --- entity publishing ---
  if (water_sensor_ != nullptr)
    water_sensor_->publish_state(water_temp_);
  if (setpoint_sensor_ != nullptr)
    setpoint_sensor_->publish_state(effective_setpoint_);
  if (power_binary_ != nullptr)
    power_binary_->publish_state(panel_on_);
  if (last_board_frame_ms_ != 0 && (now - last_board_frame_ms_) > 10000)
    burning_score_ = 0;
  burning_ = burning_score_ >= 6;
  if (burning_binary_ != nullptr)
    burning_binary_->publish_state(burning_);
}

// ---------------------------------------------------------------------------
void NavienSwitch::write_state(bool state) {
  if (hub_ != nullptr) {
    switch (kind_) {
      case 0:
        hub_->set_override_enabled(state);
        break;
      case 1:
        hub_->set_remote_power(state);
        break;
      case 2:
        hub_->set_inserted_request(state);
        break;
    }
  }
  this->publish_state(state);
}

void NavienSwitch::dump_config() { LOG_SWITCH("", "Navien switch", this); }

void NavienNumber::control(float value) {
  if (hub_ != nullptr)
    hub_->set_override_temp(value);
  this->publish_state(value);
}

void NavienNumber::dump_config() { LOG_NUMBER("", "Navien number", this); }

}  // namespace navien_bus
}  // namespace esphome
