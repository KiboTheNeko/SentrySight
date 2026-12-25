// The world around the control core: a drone, wind, the two geared stepper axes,
// the radio links and their delays. Everything the core sees goes through the same bytes
// and sensor values as on the real machine.
#pragma once
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <vector>
#include "tc_tracker.h"

namespace sim {
using namespace tc;

struct Rng {
  std::mt19937 g; std::normal_distribution<double> n{0, 1}; std::uniform_real_distribution<double> u{0, 1};
  explicit Rng(unsigned s) : g(s) {}
  double gauss(double s) { return s * n(g); }
  double range(double a, double b) { return a + (b - a) * u(g); }
};

// One axis: stepper with a magnetic spring that slips when overloaded, a springy
// gear train with 0.25 deg of backlash, and the panel as the load (report, section 10.3).
struct Axis {
  double J, K; double pos = 0, vel = 0, rot = 0, rotVel = 0, cmd = 0; int slips = 0;
  static constexpr double N = 9.375, eff = 0.92 * 0.92, Trun = 0.9 * 0.55, backlash = 0.25 * D2R;
  double Jm = 8.2e-6 * N * N, corner = 69.0 / N;      // corner speed 660 rpm at the motor
  Axis(double j, double k) : J(j), K(k) {}
  void reset(double p) { pos = rot = cmd = p; vel = rotVel = 0; well = 0; }
  void step(double target, double load, double dt) {
    cmd = target;
    // The magnetic spring repeats every 0.768 deg of output. An overloaded rotor therefore falls
    // into the next cycle by itself, which is a real lost step.
    const double lag = cmd - rot, cycle = 2 * kPi / (50 * N);
    const long w = std::lround(lag / cycle);
    if (w != well) { slips += int(std::labs(w - well)); well = w; }
    const double pull = eff * N * Trun / std::sqrt(1 + square(rotVel / corner));
    const double Tem = pull * std::sin(50 * N * lag) - 0.35 * rotVel;
    const double gap = rot - pos; double Tg = 0;
    if (gap > backlash / 2) Tg = K * (gap - backlash / 2) + 0.3 * (rotVel - vel);
    else if (gap < -backlash / 2) Tg = K * (gap + backlash / 2) + 0.3 * (rotVel - vel);
    rotVel += (Tem - Tg) / Jm * dt; rot += rotVel * dt;
    const double fric = 0.1 * std::tanh(vel / 0.005);
    vel += (Tg - fric + load) / J * dt; pos += vel * dt;
  }
  long well = 0;
};

struct Scenario {
  unsigned seed = 1; bool roof = false; double wind = 5;
  bool rtk = true, timesync = true, stored = false;
  double delayDown = 0.15, delayUp = 0.05, jitter = 0.02; double assumedDelay = 0.15;
  double storedNorthError = 0, storedTiltError = 0;
  double lossAt = -1, lossFor = 0;                     // telemetry cut, seconds after take-off
  bool signalWorks = true; bool verbose = false; const char* csv = nullptr;
};

struct Result {
  double inBeam = 0, p95 = 0, landing = 0, northErr = 0, tiltErr = 0, delayErr = 0, delayEnd = 0, meanLoss = 0, scanErr = 0;
  double lossInBeam = 1, lossMax = 0; int slipsPan = 0, slipsTilt = 0, moves = 0; double tReady = 0; bool ok = false;
  Mode last = Mode::IDLE; const char* note = "";
};

Result fly(const Scenario& sc);
}  // namespace sim
