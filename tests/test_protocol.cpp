// Host regression tests for the production codec (navien_protocol.h).
// Build: g++ -std=c++17 -I components/navien_bus tests/test_protocol.cpp -o /tmp/test_protocol
#include "navien_protocol.h"
#include <cstdio>
#include <random>
#include <fstream>
#include <set>
#include <string>
using namespace esphome::navien_bus;
static int fails = 0, total = 0;
#define CHECK(cond, ...) do { total++; if (!(cond)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// Simulate receiver: optionally drop trailing idle-high run (final 0 merged
// into idle, train submitted by timeout), add per-edge jitter.
static std::vector<Run> rx(std::vector<Run> runs, bool drop_trailing_high, int jitter_us, std::mt19937 &rng) {
  if (drop_trailing_high && !runs.empty() && !runs.back().low) runs.pop_back();
  if (jitter_us) {
    // Jitter edge times (not run lengths): errors must not accumulate.
    std::uniform_int_distribution<int> d(-jitter_us, jitter_us);
    std::vector<int> edge; int acc = 0;
    for (auto &r : runs) { acc += (int) r.dur; edge.push_back(acc + d(rng)); }
    int prev = 0;
    for (size_t i = 0; i < runs.size(); i++) {
      int v = edge[i] - prev; prev = edge[i];
      runs[i].dur = v < 20 ? 20 : (uint32_t) v;
    }
  }
  return runs;
}
int main() {
  std::mt19937 rng(42);
  // 40..80 all temperatures, with and without trailing high, with jitter
  for (int t = 40; t <= 80; t++) {
    uint32_t v = make_setpoint_frame(t);
    for (bool drop : {false, true}) {
      auto f = decode_burst(rx(synthesize_frame(v), drop, 0, rng));
      CHECK(f.ok && f.checksum_ok && f.value == v && f.is_setpoint && f.setpoint_temp == t,
            "temp %d drop=%d got %05X", t, drop, f.value);
    }
    auto f = decode_burst(rx(synthesize_frame(v), true, 30, rng));
    CHECK(f.value == v, "temp %d jitter got %05X want %05X", t, f.value, v);
  }
  // Known frames
  struct { uint32_t v; const char *name; } known[] = {
      {0xCA3FF, "CA3FF off"}, {0xB13AC, "B13AC keepalive"}, {0xAB300, "AB300 aux"},
      {0xBA396, "BA396 45C alt"}, {0xBB397, "BB397 46C alt"}, {0xB5328, "40C"}, {0xB0350, "80C"},
      {0xBA33C, "60C"}, {0xB0341, "65C"}};
  for (auto &k : known) {
    for (bool drop : {false, true}) {
      auto f = decode_burst(rx(synthesize_frame(k.v), drop, 0, rng));
      CHECK(f.ok && f.value == k.v, "%s drop=%d got %05X", k.name, drop, f.value);
    }
  }
  // B13AC must not be a setpoint; alt only for captured values
  auto ka = decode_burst(synthesize_frame(0xB13AC));
  CHECK(!ka.is_setpoint, "B13AC misclassified as setpoint %d", ka.setpoint_temp);
  auto alt = decode_burst(synthesize_frame(0xBA396));
  CHECK(alt.is_setpoint && alt.setpoint_temp == 45 && alt.alt_encoding, "BA396 alt");
  // AB300 checksum exception is real (formula gives A, wire has B)
  auto aux = decode_burst(synthesize_frame(0xAB300));
  CHECK(aux.ok && !aux.checksum_ok, "AB300 checksum exception");
  // Two frames back to back (bypass train: board + thermostat, 0.28ms gap)
  auto train = synthesize_frame(0x03326);  // cmd0 water 38C-ish pattern w/ valid chk below
  train = synthesize_frame((0u << 16) | ((uint32_t) frame_checksum(0, 38) << 12) | (0x3u << 8) | 38);
  train.push_back({false, 280});
  auto t2 = synthesize_frame(0xB13AC);
  train.insert(train.end(), t2.begin(), t2.end());
  auto all = decode_all(train);
  bool saw_board = false, saw_ka = false;
  for (auto &f : all) { if (f.cmd == 0 && f.data == 38) saw_board = true; if (f.value == 0xB13AC) saw_ka = true; }
  CHECK(saw_board && saw_ka, "train decode board=%d ka=%d n=%u", saw_board, saw_ka, (unsigned) all.size());
  // Incomplete / corrupted frames rejected by checksum gate criteria
  auto trunc = synthesize_frame(0xCA3FF); trunc.resize(3);
  auto tf = decode_burst(trunc);
  CHECK(!tf.ok || !tf.checksum_ok, "truncated frame accepted %05X", tf.value);
  uint32_t bad = make_setpoint_frame(50) ^ 0x10;
  auto bf = decode_burst(synthesize_frame(bad));
  CHECK(!bf.checksum_ok, "corrupted frame checksum passed");
  // --- Real capture replay (sigrok .sr, D0 divider midpoint, 1MHz) ---
  // tests/captures/*.runs are extracted run lists; see tests/README.md.
  for (const char *path : {"tests/captures/capture-2.runs", "tests/captures/capture-3.runs",
                           "tests/captures/capture-124.runs"}) {
    std::ifstream in(path);
    CHECK(in.good(), "capture file missing: %s", path);
    if (!in.good()) continue;
    std::vector<Run> train;
    std::set<uint32_t> seen;
    int valid = 0;
    std::string line;
    auto flush = [&]() {
      for (auto &f : decode_all(train))
        if (f.ok && (f.checksum_ok || f.value == 0xAB300)) { valid++; seen.insert(f.value); }
      train.clear();
    };
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      int lvl; unsigned dur;
      if (sscanf(line.c_str(), "%d %u", &lvl, &dur) != 2) continue;
      train.push_back({lvl == 0, dur});  // D0 low = bus low
      if (lvl == 1 && dur > 3000) flush();
    }
    flush();
    printf("%s: %d valid frames, %u distinct\n", path, valid, (unsigned) seen.size());
    CHECK(valid > 50, "%s too few valid frames: %d", path, valid);
    if (std::string(path).find("capture-3") != std::string::npos) {
      CHECK(seen.count(0xCA3FF), "capture-3 missing CA3FF");
      CHECK(seen.count(0xB13AC), "capture-3 missing B13AC");
      CHECK(seen.count(0xBA32D), "capture-3 missing BA32D (45C direct)");
    }
    if (std::string(path).find("capture-124") != std::string::npos) {
      // 40..80 sweep: most direct setpoint frames should appear
      int found = 0;
      for (int t = 40; t <= 80; t += 5) if (seen.count(make_setpoint_frame(t))) found++;
      CHECK(found >= 7, "capture-124 sweep frames found %d/9", found);
    }
  }
  printf("%d/%d passed\n", total - fails, total);
  return fails ? 1 : 0;
}
