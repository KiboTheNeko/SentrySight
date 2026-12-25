// Chooses how to move. For the next 2.5 s of predicted drone motion it tries every
// way of following it: normal, flipped over the top, and one or more turns of the pan
// axis away. Each try respects the motor limits, and the one that keeps the beam
// closest to the drone wins. Overhead passes, cable unwinding and hovering straight
// above all come out of this one rule.
#pragma once
#include "tc_config.h"
namespace tc {
struct AxisRef { double pos = 0, vel = 0, acc = 0; };

class Planner {
 public:
  static constexpr int kN = 25;
  static constexpr double kDt = 0.1;
  static constexpr double kSwitch = 20;   // deg^2 a new plan must win by
  explicit Planner(const Config& c) : cfg_(c) {}
  void reset(double pan, double tilt) { pan_ = {pan, 0, 0}; tilt_ = {tilt, 0, 0}; have_ = false; }
  // dirs[j] = drone direction in the mast frame j*kDt from now, soon = 'ahead' s from now
  // tiltZero = encoder reading of a level panel. dt = time since the last call.
  void step(const Vec3 (&dirs)[kN + 1], const Vec3& soon, double ahead, double tiltZero, double dt);
  // Drive straight to encoder angles (calibration, parking).
  void moveTo(double pan, double tilt, double panRate, double dt);
  AxisRef pan() const { return pan_; }
  AxisRef tilt() const { return tilt_; }
  double expectedMiss() const { return miss_; }  // rad, now
  int largeMoves = 0;
 private:
  double tryPath(const double* target, const double* w, const Vec3 (&dirs)[kN + 1], double tiltZero, double& u0);
  const Config& cfg_; AxisRef pan_, tilt_;
  bool have_ = false; double goal_ = 0, miss_ = 0;
};
// Tilt (0 = level, 90 deg = up, more = over the top) that best points at d for a given pan.
double bestTilt(const Vec3& d, double pan);
void profile(AxisRef& r, double target, double rate, double accel, double dt);
}  // namespace tc
