// Production receive-path tests: Framer + InsertMachine from the firmware
// headers, driven edge by edge (synthetic and real capture replay).
// Build: g++ -std=c++17 -I components/navien_bus tests/test_receive_path.cpp -o /tmp/test_rx
#include "navien_framer.h"
#include "navien_state.h"
#include <cstdio>
#include <fstream>
#include <set>
#include <string>
using namespace esphome::navien_bus;
static int fails = 0, total = 0;
#define CHECK(cond, ...) do { total++; if (!(cond)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// Feed runs as edges into a Framer, polling every loop_us with phase offset;
// collect decoded valid frame values.
static std::set<uint32_t> replay(std::vector<Run> runs, uint32_t loop_us, uint32_t phase_us) {
  runs.insert(runs.begin(), {false, 1000});  // idle-high before first frame
  Framer fr;
  std::set<uint32_t> seen;
  uint32_t t = 0;
  size_t i = 0;
  bool pin_high = false;  // bus idle high = pin low
  fr.feed_edge(0, pin_high);
  uint32_t next_poll = phase_us;
  auto poll = [&](uint32_t now) {
    std::vector<Run> train;
    if (fr.poll(now, train))
      for (auto &f : decode_all(train))
        if (f.ok && (f.checksum_ok || f.value == 0xAB300)) seen.insert(f.value);
  };
  while (i < runs.size()) {
    uint32_t edge_t = t + runs[i].dur;
    while (next_poll < edge_t) { poll(next_poll); next_poll += loop_us; }
    t = edge_t;
    pin_high = runs[i].low;  // entering run i+1 level handled by edge below
    // edge at end of run i: level becomes runs[i+1].low (pin high = bus low)
    bool next_pin_high = (i + 1 < runs.size()) ? runs[i + 1].low : false;
    fr.feed_edge(t, next_pin_high);
    i++;
  }
  for (uint32_t now = t; now <= t + 20000 + loop_us; now += loop_us) poll(now);
  return seen;
}

// Replay a complete frame ending at a known absolute time. Only the edge
// buffer and poll() use low 32 bits, exactly as in NavienBus::loop().
static uint64_t receive_ms(uint64_t end_us, uint32_t delay_us) {
  Framer fr;
  uint64_t t = end_us - 6390;
  fr.seed(static_cast<uint32_t>(t - 3000), false);
  fr.feed_edge(static_cast<uint32_t>(t), true);
  auto runs = synthesize_frame(0xCA3FF);
  for (size_t i = 0; i < runs.size(); ++i) {
    t += runs[i].dur;
    fr.feed_edge(static_cast<uint32_t>(t), i + 1 < runs.size() && runs[i + 1].low);
  }
  const uint64_t now_us = end_us + delay_us;
  std::vector<Run> train;
  if (!fr.poll(static_cast<uint32_t>(now_us), train) || decode_burst(train).value != 0xCA3FF)
    return 0;
  return fr.last_edge_ms(now_us);
}

static void test_uptime() {
  constexpr uint64_t wrap = 1ULL << 32;
  constexpr uint64_t hour = 3600000000ULL;
  // A 51 ms backlog crosses the same boundary as the sampled frame.
  for (uint64_t boundary : {wrap, 2 * hour, 24 * hour, 168 * hour, wrap * 1000}) {
    const auto before = receive_ms(boundary - 123, 51000);
    const auto after = receive_ms(boundary + 123, 4101);
    CHECK(before == (boundary - 123) / 1000, "edge before boundary lost");
    CHECK(after == (boundary + 123) / 1000, "edge after boundary lost");
    InsertMachine m;
    m.request_insert(boundary / 1000 - 200);
    m.update(boundary / 1000 + 60, before, after, 0, 0, 1, 1, before, after);
    CHECK(m.state() == InsertState::INSERTED, "establish across boundary");
    m.update(after + 10000, after, after + 9999, 0, 0, 2, 3);
    CHECK(m.state() == InsertState::INSERTED, "silence at exact threshold");
    m.update(after + 10001, after, after + 9999, 0, 0, 2, 3);
    CHECK(m.state() == InsertState::FAULT && !m.relays_on(), "real A silence");
    m.request_insert(after + 11000, 2, 3);
    auto retry = receive_ms(boundary + 11200000, 51000);
    m.update(after + 12000, retry, retry, 0, 0, 3, 4, retry, retry);
    CHECK(m.state() == InsertState::INSERTED, "retry after boundary");
  }
  // Keep an established link alive over every microsecond rollover in a week.
  InsertMachine link;
  link.request_insert(0);
  Framer fr;
  bool healthy = true;
  for (uint32_t sec = 1; sec <= 7 * 86400; ++sec) {
    uint64_t now_us = uint64_t(sec) * 1000000;
    fr.seed(static_cast<uint32_t>(now_us - 51000), false);
    uint64_t rx = fr.last_edge_ms(now_us);
    link.update(now_us / 1000, rx, rx, 0, 0, sec, sec);
    if (rx != now_us / 1000 - 51 || link.state() != InsertState::INSERTED) {
      healthy = false;
      break;
    }
  }
  CHECK(healthy, "one week of uninterrupted traffic");
}

int main() {
  test_uptime();
  // 02320 board frame with long internal high run, various loop periods
  auto frame = synthesize_frame(0x02320);
  // stretch one high run to 2319us like capture-3 (insert extra idle-like
  // high inside frame is not protocol-legal; instead test real capture)
  for (uint32_t loop : {250u, 1000u, 5000u, 20000u})
    for (uint32_t phase : {0u, 333u, 777u}) {
      auto seen = replay(frame, loop, phase);
      CHECK(seen.count(0x02320), "02320 loop=%u phase=%u", loop, phase);
    }
  // CA3FF through framer
  for (uint32_t loop : {1000u, 7000u}) {
    auto seen = replay(synthesize_frame(0xCA3FF), loop, 0);
    CHECK(seen.count(0xCA3FF), "CA3FF framer loop=%u", loop);
  }
  // Real capture-3 edge replay at 1ms loop, two phases; backlog 51ms loop
  std::vector<Run> cap;
  std::ifstream in("tests/captures/capture-3.runs");
  CHECK(in.good(), "capture-3 runs present");
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    int lvl; unsigned dur;
    if (sscanf(line.c_str(), "%d %u", &lvl, &dur) == 2) cap.push_back({lvl == 0, dur});
  }
  for (uint32_t loop : {1000u, 3000u, 51000u}) {
    auto seen = replay(cap, loop, 0);
    CHECK(seen.count(0xCA3FF) && seen.count(0xB13AC) && seen.count(0x02320),
          "capture-3 replay loop=%u distinct=%u", loop, (unsigned) seen.size());
  }
  // --- Insert state machine ---
  {
    InsertMachine m;
    CHECK(m.state() == InsertState::BYPASS && !m.relays_on(), "initial bypass");
    m.request_insert(1000);
    CHECK(m.relays_on() && m.state() == InsertState::INSERTING, "inserting relays on");
    // bypass-era history (last_valid before insert) must not confirm
    m.update(1100, 900, 900, 0, 0, 0, 0);
    CHECK(m.state() == InsertState::INSERTING, "stale history rejected");
    // fresh both sides
    m.update(1200, 1150, 1180, 0, 0, 1, 1);
    CHECK(m.state() == InsertState::INSERTED, "both fresh -> inserted");
    // single-side silence
    m.update(1200 + 10001, 1150, 11000, 0, 0, 1, 5);
    CHECK(m.state() == InsertState::FAULT && !m.relays_on(), "board silence fault");
    // latched: update does not reinsert
    m.update(20000, 19900, 19900, 0, 0, 9, 9);
    CHECK(m.state() == InsertState::FAULT, "fault latched");
    // manual retry
    m.request_insert(21000, 9, 9);
    CHECK(m.state() == InsertState::INSERTING, "manual retry");
    m.update(21500, 21400, 21450, 0, 0, 10, 10);
    CHECK(m.state() == InsertState::INSERTED, "retry inserted");
    // manual exit
    m.request_bypass();
    CHECK(m.state() == InsertState::BYPASS && !m.relays_on(), "manual exit");
  }
  {
    // first insert with A segment never producing a frame -> window fault,
    // not immediate fault in the same update
    InsertMachine m;
    m.request_insert(0);
    m.update(1, 0, 0, 0, 0);
    CHECK(m.state() == InsertState::INSERTING, "no immediate fault");
    m.update(5001, 0, 4000, 0, 0, 0, 1);
    CHECK(m.state() == InsertState::FAULT, "window expiry fault");
  }
  {
    // checksum streak fault
    InsertMachine m;
    m.request_insert(0);
    m.update(100, 50, 60, 0, 0, 1, 1);
    m.update(200, 150, 160, 25, 0, 2, 2);
    CHECK(m.state() == InsertState::FAULT, "checksum streak fault");
  }
  {
    // Window boundary: B frame first valid at 5.2s, update at 6s -> fault
    InsertMachine m;
    m.request_insert(0, 0, 0);
    m.update(6000, 100, 5200, 0, 0, 1, 1);
    CHECK(m.state() == InsertState::FAULT, "late fresh frame must not confirm");
  }
  {
    // Same-millisecond history does not count as fresh
    InsertMachine m;
    m.request_insert(1000, 3, 3);
    m.update(1100, 1000, 1000, 0, 0, 4, 4);
    CHECK(m.state() == InsertState::INSERTING, "same-ms frame rejected");
  }
  {
    // Framer timestamp regression: poll earlier than last edge
    Framer fr;
    fr.feed_edge(1000, false);
    fr.feed_edge(2000, true);   // sync low start at 1000
    std::vector<Run> out;
    CHECK(!fr.poll(1990, out), "poll before last edge must not emit");
    CHECK(!fr.poll(1500, out), "poll regression must not emit");
  }
  {
    // Restart safety: a fresh machine always starts in bypass
    InsertMachine m;
    CHECK(m.state() == InsertState::BYPASS && !m.relays_on(), "restart starts bypass");
  }
  {
    // Delayed check: both frames arrived in-window, update runs at 6s
    InsertMachine m;
    m.request_insert(0, 0, 0);
    m.update(6000, 1000, 4900, 0, 0, 1, 1);
    CHECK(m.state() == InsertState::INSERTED, "in-window frames, delayed check");
  }
  {
    // Framer reset clears all history; residual pre-reset frame cannot emit
    Framer fr;
    fr.feed_edge(0, false);
    fr.feed_edge(1000, true);
    fr.feed_edge(2000, false);
    fr.reset();
    std::vector<Run> out;
    CHECK(!fr.poll(100000, out), "reset framer emits nothing");
    CHECK(fr.size() == 0, "reset size 0");
    // seed then a full frame still decodes
    fr.seed(200000, false);
    fr.feed_edge(203000, true);  // >2ms idle gap ends resync, sync begins
    auto runs = synthesize_frame(0xB13AC);
    uint32_t t = 203000;
    for (size_t i = 0; i < runs.size(); i++) {
      t += runs[i].dur;
      fr.feed_edge(t, (i + 1 < runs.size()) ? runs[i + 1].low : false);
    }
    bool got = false;
    for (uint32_t now = t; now < t + 20000; now += 1000)
      if (fr.poll(now, out))
        for (auto &f : decode_all(out)) if (f.value == 0xB13AC) got = true;
    CHECK(got, "seeded framer decodes next frame");
  }
  {
    // Window overwrite repro: first frames in-window, later frames and
    // delayed check after window -> must confirm via latched first times
    InsertMachine m;
    m.request_insert(0, 0, 0);
    m.update(5200, 5093, 5100, 0, 0, 2, 2, 4893, 4900);
    CHECK(m.state() == InsertState::INSERTED, "latched first frames confirm");
  }
  {
    // Phase scan: seed at every offset inside sync/data of CA3FF and
    // B13AC; residual frame must never decode. Next full frame must.
    for (uint32_t frame_v : {0xCA3FFu, 0xB13ACu, 0xBA32Du}) {
      auto runs = synthesize_frame(frame_v);
      // build edge list
      std::vector<std::pair<uint32_t,bool>> edges;
      uint32_t t = 1000;
      edges.push_back({1000, true});
      for (size_t i = 0; i < runs.size(); i++) {
        t += runs[i].dur;
        edges.push_back({t, (i + 1 < runs.size()) ? runs[i + 1].low : false});
      }
      int leaked = 0;
      for (uint32_t off = 1; off < 6400; off++) {
        Framer fr;
        uint32_t seed_t = 1000 + off;
        bool lvl = false;
        for (auto &e : edges) if (e.first <= seed_t) lvl = e.second;
        fr.seed(seed_t, lvl);
        for (auto &e : edges) if (e.first > seed_t) fr.feed_edge(e.first, e.second);
        std::vector<Run> out;
        for (uint32_t now = t; now < t + 20000; now += 500)
          if (fr.poll(now, out))
            for (auto &f : decode_all(out))
              if (f.value == frame_v && f.ok) leaked++;
      }
      CHECK(leaked == 0, "phase scan frame %05X leaked %d", frame_v, leaked);
    }
  }
  printf("%d/%d passed\n", total - fails, total);
  return fails ? 1 : 0;
}
