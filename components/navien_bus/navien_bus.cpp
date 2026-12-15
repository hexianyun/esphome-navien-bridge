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
      if (next == c.edge_tail) {
        c.edge_overflow++;
        continue;
      }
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

    c.sample_lvl = (uint8_t) gpio_get_level(c.rx_gpio);
    c.framer.feed_edge((uint32_t) esp_timer_get_time(), c.sample_lvl != 0);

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

  if (auto_insert_)
    ch_[0].first_fresh_ms = 0;
    ch_[1].first_fresh_ms = 0;
    machine_.request_insert((uint32_t) (esp_timer_get_time() / 1000),
                            ch_[0].frames_ok, ch_[1].frames_ok);
  apply_machine_();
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
void NavienBus::emit_frame_(int ci, const std::vector<Run> &train) {
  Channel &c = ch_[ci];
  c.last_frame_ms = millis();
  if (!machine_.relays_on()) {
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
          c.last_valid_ms = (uint32_t) (esp_timer_get_time() / 1000);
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
  c.last_valid_ms = (uint32_t) (esp_timer_get_time() / 1000);
  if (machine_.state() == InsertState::INSERTING && c.first_fresh_ms == 0)
    c.first_fresh_ms = c.last_valid_ms;
  note_traffic_(f);
  on_frame_(ci, train, f);
}

void NavienBus::note_traffic_(const DecodedFrame &f) {
  uint32_t now = millis();
  last_any_frame_ms_ = now;
  if (f.cmd == 0x0 && f.checksum_ok) {
    water_temp_ = (float) f.data;
    last_water_ms_ = now;
    last_board_frame_ms_ = now;
    last_burning_ms_ = now;  // cmd0 proves board alive; burning=false is valid
    if (burning_score_ > 0)
      burning_score_--;
  } else if (f.cmd == 0x4 || f.cmd == 0x5) {
    // Board status frames: Cmd family switches 0 -> 4/5 while the burner
    // heats (observed in the 2026-12-04 sweep). Provisional burning signal.
    last_board_frame_ms_ = now;
    if (burning_score_ < 10)
      burning_score_ += 2;
    last_burning_ms_ = now;
  }
  if (f.value == FRAME_VALUE_OFF) {
    panel_on_ = false;
    last_panel_frame_ms_ = now;
  } else if (f.cmd == 0xB) {
    panel_on_ = true;
    last_panel_frame_ms_ = now;
    if (f.is_setpoint && !override_enabled_ && remote_power_) {
      effective_setpoint_ = (float) f.setpoint_temp;
      last_setpoint_ms_ = now;
    }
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
    if (tx_start_(to_ch, synthesize_frame(make_setpoint_frame(t)))) {
      effective_setpoint_ = (float) t;
      last_setpoint_ms_ = millis();
    }
    return;
  }
  tx_start_(to_ch, runs);
}

// ---------------------------------------------------------------------------
// TX engine: esp_timer one-shot chain playing a run list. Self-terminating:
// a hung CPU can never hold the bus down, and GPIO reset releases the bus.
bool NavienBus::tx_start_(int ci, const std::vector<Run> &runs) {
  Channel &c = ch_[ci];
  if (runs.empty())
    return false;
  if (c.tx_active) {
    c.tx_dropped++;
    ESP_LOGW(TAG, "TX ch%d busy, frame dropped (total %u)", ci, (unsigned) c.tx_dropped);
    return false;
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
    return false;
  c.tx_idx = 0;
  c.tx_active = true;
  return tx_step_(ci);
}

void NavienBus::stop_tx_() {
  for (int ci = 0; ci < 2; ci++) {
    Channel &c = ch_[ci];
    if (c.tx_timer != nullptr)
      esp_timer_stop(c.tx_timer);
    portENTER_CRITICAL(&c.tx_mux);
    c.tx_gen++;  // invalidate any callback already running
    c.tx_active = false;
    c.tx_idx = c.tx_runs.size();
    gpio_set_level(c.tx_gpio, 0);  // release bus inside the same critical section
    portEXIT_CRITICAL(&c.tx_mux);
  }
}

void NavienBus::apply_machine_() {
  bool on = machine_.relays_on();
  if (!on)
    stop_tx_();
  gpio_set_level(pin_num(relay1_pin_), on ? 1 : 0);
  gpio_set_level(pin_num(relay2_pin_), on ? 1 : 0);
  if (inserted_binary_ != nullptr)
    inserted_binary_->publish_state(machine_.state() == InsertState::INSERTED);
  ESP_LOGI(TAG, "insert state -> %d relays=%s fault=%s", (int) machine_.state(),
           ONOFF(on), machine_.fault_reason());
}

void NavienBus::tx_cb_(void *arg) {
  auto *ctx = (IsrCtx *) arg;
  ctx->bus->tx_step_(ctx->ch);
}

bool NavienBus::tx_step_(int ci) {
  Channel &c = ch_[ci];
  uint32_t gen = c.tx_gen.load();
  if (!c.tx_active) {
    gpio_set_level(c.tx_gpio, 0);
    return false;
  }
  if (c.tx_idx >= c.tx_runs.size()) {
    gpio_set_level(c.tx_gpio, 0);
    c.tx_active = false;
    return true;
  }
  Run r;
  portENTER_CRITICAL(&c.tx_mux);
  if (!c.tx_active || c.tx_gen.load() != gen || c.tx_idx >= c.tx_runs.size()) {
    gpio_set_level(c.tx_gpio, 0);
    portEXIT_CRITICAL(&c.tx_mux);
    return false;
  }
  r = c.tx_runs[c.tx_idx++];  // copy by value inside the lock
  gpio_set_level(c.tx_gpio, r.low ? 1 : 0);  // LED on = pull bus low
  portEXIT_CRITICAL(&c.tx_mux);
  if (esp_timer_start_once(c.tx_timer, r.dur > 40 ? r.dur : 40) != ESP_OK ||
      c.tx_gen.load() != gen) {
    gpio_set_level(c.tx_gpio, 0);
    c.tx_active = false;
    c.tx_dropped++;
    ESP_LOGW(TAG, "TX ch%d timer start failed/stopped, released", ci);
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
void NavienBus::set_inserted_request(bool ins) {
  if (ins) {
    for (int ci = 0; ci < 2; ci++) {
      ch_[ci].edge_tail = ch_[ci].edge_head.load();
      ch_[ci].framer.seed((uint32_t) esp_timer_get_time(),
                          gpio_get_level(ch_[ci].rx_gpio) != 0);
      ch_[ci].sample_lvl = (uint8_t) gpio_get_level(ch_[ci].rx_gpio);
    }
    ch_[0].first_fresh_ms = 0;
    ch_[1].first_fresh_ms = 0;
    machine_.request_insert((uint32_t) (esp_timer_get_time() / 1000),
                            ch_[0].frames_ok, ch_[1].frames_ok);
  }
  else
    machine_.request_bypass();
  apply_machine_();
}

void NavienBus::set_remote_power(bool on) {
  remote_power_ = on;
  ESP_LOGI(TAG, "remote power -> %s", ONOFF(on));
}

void NavienBus::loop() {
  PollingComponent::loop();
  for (int ci = 0; ci < 2; ci++) {
    Channel &c = ch_[ci];
    while (c.edge_tail.load() != c.edge_head.load()) {
      uint32_t tail = c.edge_tail.load();
      uint32_t t = c.edge_t[tail];
      bool pin_high = c.edge_lvl[tail] != 0;
      c.edge_tail = (tail + 1) % Channel::EDGE_N;
      c.framer.feed_edge(t, pin_high);
    }
    if (c.edge_overflow.load() > 0 || c.framer.overflowed()) {
      ESP_LOGW(TAG, "RX ch%d overflow (edges %u), train invalidated", ci,
               (unsigned) c.edge_overflow.load());
      c.edge_overflow = 0;
      c.framer.reset();
      c.bad_streak++;
    }
    // Time snapshot AFTER draining edges, so poll never sees a time
    // earlier than the newest edge it just fed the framer.
    uint32_t now_us = (uint32_t) esp_timer_get_time();
    std::vector<Run> train;
    if (c.framer.poll(now_us, train) && train.size() > 2)
      emit_frame_(ci, train);
  }
}

void NavienBus::update() {
  uint32_t now = millis();
  static uint32_t last_stat_ms = 0;
  if (now - last_stat_ms > 5000) {
    last_stat_ms = now;
    for (int ci = 0; ci < 2; ci++) {
      Channel &c = ch_[ci];
      ESP_LOGI(TAG, "STAT ch%d gpio=%d lvl=%d edges=%u runs=%u ok=%u bad=%u txdrop=%u state=%d fault=%s",
               ci, (int) c.rx_gpio, (int) gpio_get_level(c.rx_gpio),
               (unsigned) c.edge_total, (unsigned) c.framer.size(),
               (unsigned) c.frames_ok, (unsigned) c.frames_bad, (unsigned) c.tx_dropped,
               (int) machine_.state(), machine_.fault_reason());
    }
  }
  uint32_t now_sample = (uint32_t) (esp_timer_get_time() / 1000);
  if (machine_.update(now_sample, ch_[0].last_valid_ms, ch_[1].last_valid_ms,
                      ch_[0].bad_streak, ch_[1].bad_streak,
                      ch_[0].frames_ok, ch_[1].frames_ok,
                      ch_[0].first_fresh_ms, ch_[1].first_fresh_ms))
    apply_machine_();

  // --- stale expiry, per quantity ---
  if (last_water_ms_ != 0 && (now - last_water_ms_) > 10000)
    water_temp_ = NAN;
  bool panel_stale = last_panel_frame_ms_ == 0 ||
                     (now - last_panel_frame_ms_) > 10000;
  bool burning_stale = last_burning_ms_ == 0 ||
                       (now - last_burning_ms_) > 10000;
  if (last_setpoint_ms_ != 0 && (now - last_setpoint_ms_) > 10000)
    effective_setpoint_ = NAN;
  if (last_burning_ms_ != 0 && (now - last_burning_ms_) > 10000)
    burning_score_ = 0;

  if (water_sensor_ != nullptr)
    water_sensor_->publish_state(water_temp_);
  if (setpoint_sensor_ != nullptr)
    setpoint_sensor_->publish_state(effective_setpoint_);
  if (power_binary_ != nullptr) {
    if (panel_stale)
      power_binary_->invalidate_state();  // HA shows Unknown, not stale OFF
    else
      power_binary_->publish_state(panel_on_);
  }
  burning_ = burning_score_ >= 6;
  if (burning_binary_ != nullptr) {
    if (burning_stale)
      burning_binary_->invalidate_state();
    else
      burning_binary_->publish_state(burning_);
  }
}

// ---------------------------------------------------------------------------
void NavienSwitch::setup() {
  // ESPHome switch platforms must apply the restore mode themselves;
  // without this, restore_mode in YAML has no effect.
  auto initial = this->get_initial_state_with_restore_mode();
  if (initial.has_value())
    this->write_state(*initial);
}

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
