// The 1 kHz PID loop of one axis: PI on the encoder angle, D from the gyro, and
// feed-forward of the planned rate. Output is the angle the stepper should hold.
#pragma once
#include "tc_config.h"
#include "tc_planner.h"
namespace tc {
class AxisLoop {
 public:
  AxisLoop(const Config& c, const AxisConfig& a) : cfg_(c), a_(a) {}
  // Start from standstill. steps = present step counter as an output angle.
  void start(double enc, double steps);
  // enc and gyro measured now, steps = angle the step counter stands at. Returns the new command.
  double step(const AxisRef& ref, double enc, double gyro, double steps, double dt);
  double error() const { return e_; }
  uint32_t skips() const { return skips_; }
 private:
  const Config& cfg_; const AxisConfig& a_;
  double base_ = 0, out_ = 0, integ_ = 0, w_ = 0, bias_ = 0, e_ = 0, link_ = 0, prevEnc_ = 0, slow_ = 0;
  uint32_t skips_ = 0;
};

// Absolute pan angle over several turns from two encoders geared to each other.
double vernierPan(double output, double layshaft, double ratio, double lo, double hi, double* residual = nullptr);
}  // namespace tc
