// One axis drive: stepper with a magnetic spring that slips when overloaded, a springy gear train
// with 0.25 deg of backlash. Same numbers as firmware/sim. Gazebo owns the load (the panel); this
// class works out the torque that the gears put on it during one physics step.
#pragma once
#include <cmath>
#include "tc_math.h"
namespace sentrysight {
class GearedStepper {
 public:
  static constexpr double kRatio = 9.375;
  double rotor = 0, rotorVel = 0;       // as output angles
  int slips = 0;
  double command = 0;                   // step position actually sent to the motor

  GearedStepper(double loadInertia, double stiffness) : J_(loadInertia), K_(stiffness) {}
  void reset(double pos) { rotor = command = pos; rotorVel = 0; well_ = 0; }

  // Moves the step count from the present command to `target` over dt. The short steps need a guess of
  // how the load moves inside dt, so a copy of it runs along; the next call starts from Gazebo again.
  // Returns the mean torque on the load, friction included, wind not included.
  double step(double target, double pos, double vel, double wind, double dt) {
    constexpr int n = 20;
    const double h = dt / n, from = command;
    double sum = 0;
    for (int i = 1; i <= n; ++i) {
      command = from + std::round((target - from) / kStep * i / n) * kStep;
      const double lag = command - rotor, cycle = 2 * tc::kPi / (50 * kRatio);
      const long w = std::lround(lag / cycle);                    // fell into the next magnetic cycle = lost step
      if (w != well_) { slips += int(std::labs(w - well_)); well_ = w; }
      const double pull = kEff * kRatio * kTorque / std::sqrt(1 + tc::square(rotorVel / kCorner));
      const double motor = pull * std::sin(50 * kRatio * lag) - 0.35 * rotorVel;
      const double gap = rotor - pos;
      double gear = 0;
      if (gap > kBacklash / 2) gear = K_ * (gap - kBacklash / 2) + 0.3 * (rotorVel - vel);
      else if (gap < -kBacklash / 2) gear = K_ * (gap + kBacklash / 2) + 0.3 * (rotorVel - vel);
      rotorVel += (motor - gear) / kRotorJ * h;
      rotor += rotorVel * h;
      const double t = gear - 0.1 * std::tanh(vel / 0.005);
      vel += (t + wind) / J_ * h;
      pos += vel * h;
      sum += t;
    }
    command = target;
    return sum / n;
  }
  static constexpr double kStep = 0.012 * tc::D2R;                // one microstep at the output

 private:
  static constexpr double kEff = 0.92 * 0.92, kTorque = 0.9 * 0.55, kBacklash = 0.25 * tc::D2R,
                          kRotorJ = 8.2e-6 * kRatio * kRatio, kCorner = 69.0 / kRatio;
  double J_, K_;
  long well_ = 0;
};
}  // namespace sentrysight
