// Signal strength as a pointing sensor. Two Kalman filters use the same beam model:
//  AlignFilter  while telemetry works: learns the small errors in north, tilt and delay.
//  SignalPilot  when telemetry stops: follows the drone on signal strength alone.
#pragma once
#include "tc_config.h"
#include "tc_estimator.h"
#include "tc_mount.h"
namespace tc {

double beamLoss(const Config& c, double az, double el);   // dB below the peak, >= 0

class AlignFilter {
 public:
  explicit AlignFilter(const Config& c) : cfg_(c) { reset(1 * D2R, 0.5 * D2R, c.delaySigmaUnsynced); }
  void reset(double sNorth, double sTilt, double sDelay);
  void setDelaySigma(double s);           // called when clock sync starts or stops
  // pan, tilt = encoder angles when this sample was really taken, at time t
  void update(double dBm, double t, double pan, double tilt, const DroneEstimator& e, const Mount& m);
  double north() const { return x_[0]; }
  double tilt() const { return x_[1]; }
  double delay() const { return x_[2]; }
  double refPower() const { return x_[3]; }
  double sigma(int i) const { return std::sqrt(P_[i][i]); }
  double residual() const { return resid_; }
  bool haveSignalModel() const { return started_; }
 private:
  double model(const double* x, double t, double pan, double tilt, const DroneEstimator&, const Mount&) const;
  const Config& cfg_; double x_[4], P_[4][4]; bool started_ = false; double last_ = 0, resid_ = 0;
};

class SignalPilot {
 public:
  explicit SignalPilot(const Config& c) : cfg_(c) {}
  // dir, rate: last trusted direction (mast frame) and its angular motion
  void start(double t, const Vec3& dir, const Vec3& dirRate, double sigma, double expectedPeak);
  void update(double dBm, double t, double pan, double tilt, const Mount& m);
  Vec3 dirAt(double t) const;
  double sigma() const;
 private:
  void axes(Vec3& a, Vec3& b) const;
  void predict(double t);
  const Config& cfg_; Vec3 d0_; double t_ = 0;
  double x_[5], P_[5][5];  // offset a, offset b (rad), their rates, peak power (dBm)
};
}  // namespace tc
