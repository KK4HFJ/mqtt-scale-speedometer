// Host test for speedo_core.h: g++ -std=c++17 -I../speedometer -o speedo_test speedo_test.cpp && ./speedo_test
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>
#include "speedo_core.h"
#include "tag_window.h"

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)

// Simulate a train: front reaches sensor `first` at t0, the other at t0 + gapUs; each
// sensor then sees `cars` cars, each covering it for carUs with gaps of gapCarUs.
struct Edge { uint32_t t; int sensor; bool covered; };

static std::vector<SpeedoReading> run(SpeedoCore &s, std::vector<Edge> edges, uint32_t endUs, bool *timedOut = nullptr) {
  std::vector<SpeedoReading> out;
  bool a = false, b = false;
  size_t i = 0;
  for (uint32_t t = 0; t <= endUs; t += 100) {          // poll every 100 us
    while (i < edges.size() && edges[i].t <= t) {
      (edges[i].sensor == 0 ? a : b) = edges[i].covered;
      i++;
    }
    SpeedoReading r = s.update(a, b, t);
    if (r.valid) out.push_back(r);
    if (timedOut && s.timedOut()) *timedOut = true;
  }
  return out;
}

static void train(std::vector<Edge> &e, uint32_t t0, int first, uint32_t travelUs, int cars, uint32_t carUs, uint32_t gapUs) {
  for (int s = 0; s < 2; s++) {
    uint32_t start = t0 + (s == first ? 0 : travelUs);
    for (int c = 0; c < cars; c++) {
      uint32_t on = start + c * (carUs + gapUs);
      e.push_back({on, s, true});
      e.push_back({on + carUs, s, false});
    }
  }
  std::sort(e.begin(), e.end(), [](const Edge &x, const Edge &y) { return x.t < y.t; });
}

int main() {
  // Formula: 24 in in 1 s at HO (87) = 24 in/s = 1.3636 mph real = 118.6 scale mph (the 2016 post's example)
  float mph = SpeedoCore::scaleMph(24, 1.0f, 87);
  CHECK(std::fabs(mph - 118.64f) < 0.05f, "24 in in 1.000 s at 1:87 = 118.6 scale mph");
  CHECK(std::fabs(SpeedoCore::scaleMph(10, 2.0f, 160) - 45.45f) < 0.05f, "10 in in 2 s at 1:160 = 45.5 scale mph");

  {  // A then B
    SpeedoCore s(24, 87);
    std::vector<Edge> e; train(e, 1000, 0, 1000000, 1, 300000, 0);
    auto r = run(s, e, 5000000);
    CHECK(r.size() == 1 && !strcmp(r[0].dir, "AB"), "A->B gives one reading, dir AB");
    CHECK(r.size() == 1 && std::fabs(r[0].scaleMph - 118.6f) < 0.2f, "A->B speed 118.6");
  }
  {  // B then A: the 2016 sketch couldn't do this
    SpeedoCore s(24, 87);
    std::vector<Edge> e; train(e, 1000, 1, 2000000, 1, 300000, 0);
    auto r = run(s, e, 6000000);
    CHECK(r.size() == 1 && !strcmp(r[0].dir, "BA"), "B->A gives one reading, dir BA");
    CHECK(r.size() == 1 && std::fabs(r[0].scaleMph - 59.3f) < 0.2f, "B->A speed 59.3 (2 s)");
  }
  {  // a 10-car train: gaps between cars must not start new timings
    SpeedoCore s(24, 87);
    std::vector<Edge> e; train(e, 1000, 0, 800000, 10, 250000, 40000);
    auto r = run(s, e, 10000000);
    CHECK(r.size() == 1, "10-car train gives exactly one reading");
  }
  {  // two trains, opposite directions, far apart
    SpeedoCore s(24, 87);
    std::vector<Edge> e; train(e, 1000, 0, 1000000, 3, 200000, 30000);
    std::vector<Edge> e2; train(e2, 9000000, 1, 1500000, 3, 200000, 30000);
    e.insert(e.end(), e2.begin(), e2.end());
    std::sort(e.begin(), e.end(), [](const Edge &x, const Edge &y) { return x.t < y.t; });
    auto r = run(s, e, 20000000);
    CHECK(r.size() == 2 && !strcmp(r[0].dir, "AB") && !strcmp(r[1].dir, "BA"), "two trains, AB then BA");
  }
  {  // train covers A, stops and backs out: times out, no reading, then works again
    SpeedoCore s(24, 87, 5000, 2000);
    std::vector<Edge> e = {{1000, 0, true}, {3000000, 0, false}};
    std::vector<Edge> e2; train(e2, 12000000, 1, 1000000, 1, 300000, 0);
    e.insert(e.end(), e2.begin(), e2.end());
    bool to = false;
    auto r = run(s, e, 20000000, &to);
    CHECK(to, "stopped train times out");
    CHECK(r.size() == 1 && !strcmp(r[0].dir, "BA"), "next train after a timeout is timed");
  }
  {  // micros() wraps every ~71.6 minutes
    SpeedoCore s(24, 87);
    uint32_t t0 = 0xFFFFFFFFu - 400000;               // 0.4 s before the wrap
    s.update(true, false, t0);
    SpeedoReading r = s.update(false, true, t0 + 1000000u);   // wraps
    CHECK(r.valid && std::fabs(r.scaleMph - 118.6f) < 0.2f, "timing across the micros() wrap");
  }
  {  // RFID: tags that belong to the train just timed
    RecentTags t;
    CHECK(t.add("AAAA0001", 1000), "first sighting of a tag is news");
    CHECK(!t.add("AAAA0001", 1500), "same tag again 0.5 s later is not news (loco on the reader)");
    CHECK(t.add("AAAA0001", 9000), "same tag after a gap is news again");
    const char *out[4];
    int n = t.since(20000, 30000, out, 4);
    CHECK(n == 0, "a tag seen long before the train isn't counted");
    t.add("BBBB0002", 25000);              // lead loco
    t.add("CCCC0003", 25400);              // second unit of a lash-up
    t.add("BBBB0002", 25600);              // lead seen again
    n = t.since(20000, 30000, out, 4);
    CHECK(n == 2 && !strcmp(out[0], "BBBB0002") && !strcmp(out[1], "CCCC0003"),
          "lash-up: both tags, lead loco first");
    for (int i = 0; i < 20; i++) { char u[15]; snprintf(u, sizeof u, "T%02d", i); t.add(u, 40000 + i); }
    n = t.since(40000, 40100, out, 4);
    CHECK(n == 4 && !strcmp(out[0], "T08"), "oldest tags drop out when the list is full");
    RecentTags w;                          // across the millis() wrap
    w.add("DDDD0004", 0xFFFFFF00u);
    n = w.since(0xFFFFFE00u, 0x00000100u, out, 4);
    CHECK(n == 1, "tag window across the millis() wrap");
  }
  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
