#include "tc_axis.h"
namespace tc {
void AxisLoop::start(double enc, double steps) {
  base_ = out_ = steps; integ_ = w_ = bias_ = e_ = 0; link_ = steps - enc; prevEnc_ = enc; slow_ = 0;
}

double AxisLoop::step(const AxisRef& r, double enc, double gyro, double steps, double dt) {
  e_ = r.pos - enc;

  // The encoder is right about slow motion and the gyro about fast motion. The slow
  // difference between them is the gyro's bias.
  slow_ += ((enc - prevEnc_) / dt - gyro - slow_) * dt / 2.0;
  prevEnc_ = enc; bias_ = slow_;
  w_ += (gyro + bias_ - w_) * dt / (a_.gyroTau + dt);

  // Large errors use a braking curve instead of Kp, so a slip or a jump does not overshoot.
  const double lin = a_.kp * e_, cap = std::sqrt(2 * 0.5 * a_.accelMax * std::fabs(e_));
  const double pTerm = clampd(lin, -cap - 2 * D2R, cap + 2 * D2R);
  const double raw = r.vel + pTerm + integ_;
  const double rate = clampd(raw, -a_.rateMax * 1.2, a_.rateMax * 1.2);
  if (raw == rate && std::fabs(e_) < 3 * D2R) integ_ = clampd(integ_ + a_.ki * e_ * dt, -a_.iMax, a_.iMax);

  base_ += rate * dt;
  const double want = base_ + a_.kd * (r.vel - w_);
  const double maxStep = a_.rateMax * 1.5 * dt;
  out_ += clampd(want - out_, -maxStep, maxStep);

  // Steps commanded minus angle reached is constant unless the motor slipped.
  const double link = steps - enc;
  if (std::fabs(link - link_) > cfg_.skipThreshold) { ++skips_; link_ = link; }
  else link_ += (link - link_) * dt / 0.5;
  return out_;
}

double vernierPan(double output, double lay, double ratio, double lo, double hi, double* residual) {
  double best = output, err = 1e9;
  for (int k = -3; k <= 3; ++k) {
    const double p = output + 2 * kPi * k;
    if (p < lo - 0.2 || p > hi + 0.2) continue;
    const double e = std::fabs(wrapPi(p * ratio - lay));
    if (e < err) { err = e; best = p; }
  }
  if (residual) *residual = err;
  return best;
}
}  // namespace tc
