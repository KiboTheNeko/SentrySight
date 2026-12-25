// tracker_sim                 the whole campaign (takes about a minute)
// tracker_sim fly SEED        one flight with a printed timeline, and flight.csv
#include <algorithm>
#include <cstdlib>
#include <future>
#include <thread>
#include "tc_tracker.h"   // named here so that PlatformIO finds the library
#include "sim_model.h"
using namespace sim;

static std::vector<Result> runAll(const std::vector<Scenario>& v) {
  std::vector<Result> r(v.size());
  const size_t w = std::max(1u, std::thread::hardware_concurrency());
  std::vector<std::future<void>> f;
  for (size_t i = 0; i < w; ++i) f.push_back(std::async(std::launch::async, [&, i] { for (size_t k = i; k < v.size(); k += w) r[k] = fly(v[k]); }));
  for (auto& x : f) x.get();
  return r;
}

int main(int argc, char** argv) {
  if (argc > 2 && !std::strcmp(argv[1], "fly")) {
    Scenario s; s.seed = unsigned(std::atoi(argv[2])); s.verbose = true; s.csv = "flight.csv";
    for (int i = 3; i < argc; ++i) {
      if (!std::strcmp(argv[i], "roof")) s.roof = true;
      if (!std::strcmp(argv[i], "windy")) s.wind = 11;
      if (!std::strcmp(argv[i], "nosync")) s.timesync = false, s.assumedDelay = 0.08;
      if (!std::strcmp(argv[i], "cut")) s.lossAt = 25, s.lossFor = 10;
    }
    const Result r = fly(s);
    std::printf("in beam %.1f %%, 95 %% of the time within %.2f deg, north error %.2f deg, delay error %.0f ms\nwritten: flight.csv\n", r.inBeam, r.p95, r.northErr, r.delayErr * 1e3);
    return r.ok ? 0 : 1;
  }
  struct Set { const char* name; int n; Scenario s; };
  std::vector<Set> sets;
  auto add = [&](const char* name, int n, auto set) { Scenario s; set(s); sets.push_back({name, n, s}); };
  add("Ground", 12, [](Scenario&) {});
  add("Roof 9 m", 12, [](Scenario& s) { s.roof = true; });
  add("Roof 9 m, strong wind", 12, [](Scenario& s) { s.roof = true; s.wind = 11; });
  add("No clock sync, delay set 70 ms wrong", 12, [](Scenario& s) { s.timesync = false; s.assumedDelay = 0.08; });
  add("Link equally slow both ways, 150 ms", 12, [](Scenario& s) { s.delayUp = 0.15; });
  add("Slow link, 300 ms", 12, [](Scenario& s) { s.delayDown = 0.30; });
  add("Stored setup, north 2 deg + tilt 1 deg off", 12, [](Scenario& s) { s.stored = true; s.storedNorthError = 2 * D2R; s.storedTiltError = 1 * D2R; });
  add("Telemetry cut for 5 s", 12, [](Scenario& s) { s.lossAt = 45; s.lossFor = 5; });
  std::vector<Scenario> all;
  for (auto& x : sets) for (int i = 0; i < x.n; ++i) { Scenario s = x.s; s.seed = unsigned(100 + i); all.push_back(s); }
  const auto r = runAll(all);
  std::printf("%-44s%9s%8s%8s%9s%9s%9s%10s%10s%8s\n", "", "in beam", "worst", "p95 deg", "landing", "loss dB", "north err", "delay err", "cut: beam", "slips");
  size_t k = 0; bool ok = true;
  for (auto& x : sets) {
    double in = 0, worst = 100, p = 0, la = 0, lo = 0, no = 0, de = 0, cu = 0; long sl = 0; int bad = 0;
    for (int i = 0; i < x.n; ++i, ++k) {
      if (!r[k].ok) { ++bad; std::printf("  seed %d did not fly: %s, %s\n", 100 + i, modeName(r[k].last), r[k].note); continue; }
      in += r[k].inBeam; worst = std::min(worst, r[k].inBeam); p += r[k].p95; la += r[k].landing; lo += r[k].meanLoss;
      no += std::fabs(r[k].northErr); de += r[k].delayErr; cu += r[k].lossInBeam; sl += r[k].slipsPan + r[k].slipsTilt;
    }
    const double m = std::max(1, x.n - bad);
    std::printf("%-44s%8.1f%%%7.1f%%%8.2f%8.1f%%%9.2f%9.2f%8.0fms%9.1f%%%8.1f\n", x.name, in / m, worst, p / m, la / m, lo / m, no / m, de / m * 1e3, x.s.lossAt >= 0 ? cu / m : 0.0, sl / m);
    if (bad) ok = false;
  }
  return ok ? 0 : 1;
}
