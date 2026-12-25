#include "tc_signal.h"
namespace tc {
double beamLoss(const Config& c, double az, double el) {
  const double L = 12 * (square(az / c.beamAz) + square(el / c.beamEl));  // 3 dB at the half-width
  return L < 25 ? L : 25;                                         // side lobes
}

void AlignFilter::reset(double a, double b, double d) {
  for (auto& r : P_) for (double& e : r) e = 0;
  x_[0] = x_[1] = x_[2] = x_[3] = 0;
  P_[0][0] = a * a; P_[1][1] = b * b; P_[2][2] = d * d; P_[3][3] = 100;
  started_ = false;
}
void AlignFilter::setDelaySigma(double s) {
  for (int i = 0; i < 4; ++i) P_[2][i] = P_[i][2] = 0;
  P_[2][2] = s * s; x_[2] = 0;
}

double AlignFilter::model(const double* x, double t, double pan, double tilt,
                          const DroneEstimator& e, const Mount& m) const {
  Mount k = m; k.north += x[0]; k.tiltZero += x[1];
  const Vec3 d = k.toMast(e.posAt(t + x[2]));
  double az, el; k.offset(d, pan, tilt, az, el);
  const double r = d.norm();
  return x[3] - 20 * std::log10(r > 1 ? r : 1) - beamLoss(cfg_, az, el);
}

void AlignFilter::update(double z, double t, double pan, double tilt, const DroneEstimator& e, const Mount& m) {
  const double h0 = model(x_, t, pan, tilt, e, m);
  if (!started_) { x_[3] += z - h0; started_ = true; last_ = t; return; }
  double dt = clampd(t - last_, 0, 1); last_ = t;
  { // Far off the beam (a large turn, say) the pattern is side lobes and teaches nothing.
    Mount k = m; k.north += x_[0]; k.tiltZero += x_[1]; double az, el;
    k.offset(k.toMast(e.posAt(t + x_[2])), pan, tilt, az, el);
    if (beamLoss(cfg_, az, el) > 8) return;
  }
  P_[0][0] += square(0.003 * D2R) * dt; P_[1][1] += square(0.003 * D2R) * dt;
  P_[2][2] += square(0.0005) * dt; P_[3][3] += square(0.3) * dt;
  static const double step[4] = {0.1 * D2R, 0.1 * D2R, 0.005, 0.1};
  double H[4], PH[4], S = square(cfg_.rssiSigma);
  for (int i = 0; i < 4; ++i) {
    double a[4] = {x_[0], x_[1], x_[2], x_[3]}, b[4] = {x_[0], x_[1], x_[2], x_[3]};
    a[i] += step[i]; b[i] -= step[i];
    H[i] = (model(a, t, pan, tilt, e, m) - model(b, t, pan, tilt, e, m)) / (2 * step[i]);
  }
  for (int i = 0; i < 4; ++i) { PH[i] = 0; for (int k = 0; k < 4; ++k) PH[i] += P_[i][k] * H[k]; }
  for (int i = 0; i < 4; ++i) S += H[i] * PH[i];
  const double y = z - h0;
  resid_ += 0.05 * (y - resid_);
  if (y * y > 9 * S) S = y * y / 9;       // a fade, not a pointing error: trust it less
  for (int i = 0; i < 4; ++i) x_[i] += PH[i] / S * y;
  for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) P_[i][j] -= PH[i] * PH[j] / S;
  x_[0] = clampd(x_[0], -cfg_.trimMax, cfg_.trimMax);
  x_[1] = clampd(x_[1], -cfg_.trimMax, cfg_.trimMax);
  x_[2] = clampd(x_[2], -cfg_.delayTrimMax, cfg_.delayTrimMax);
}

// Two directions at right angles to d0_: a = level, b = the other one.
void SignalPilot::axes(Vec3& a, Vec3& b) const {
  a = Vec3{0, 0, 1}.cross(d0_);
  a = a.norm() > 0.02 ? a.unit() : Vec3{1, 0, 0};
  b = d0_.cross(a).unit();
}
void SignalPilot::start(double t, const Vec3& dir, const Vec3& rate, double sig, double peak) {
  d0_ = dir.unit(); t_ = t;
  Vec3 a, b; axes(a, b);
  x_[0] = x_[1] = 0; x_[2] = rate.dot(a); x_[3] = rate.dot(b); x_[4] = peak;
  for (auto& r : P_) for (double& e : r) e = 0;
  P_[0][0] = P_[1][1] = sig * sig; P_[2][2] = P_[3][3] = square(1.5 * D2R); P_[4][4] = 4;
}
void SignalPilot::predict(double t) {
  const double T = clampd(t - t_, 0, 2); t_ = t;
  if (T <= 0) return;
  for (int i = 0; i < 2; ++i) x_[i] += T * x_[i + 2];
  for (int j = 0; j < 5; ++j) for (int i = 0; i < 2; ++i) P_[i][j] += T * P_[i + 2][j];
  for (int j = 0; j < 5; ++j) for (int i = 0; i < 2; ++i) P_[j][i] += T * P_[j][i + 2];
  const double q = square(1.5 * D2R);
  for (int i = 0; i < 2; ++i) {
    P_[i][i] += q * T * T * T / 3; P_[i + 2][i + 2] += q * T;
    P_[i][i + 2] += q * T * T / 2; P_[i + 2][i] += q * T * T / 2;
  }
  P_[4][4] += square(0.3) * T;
}
Vec3 SignalPilot::dirAt(double t) const {
  Vec3 a, b; axes(a, b);
  const double h = clampd(t - t_, -2, 1);
  return (d0_ + a * std::tan(clampd(x_[0] + h * x_[2], -1.2, 1.2)) + b * std::tan(clampd(x_[1] + h * x_[3], -1.2, 1.2))).unit();
}
double SignalPilot::sigma() const { return std::sqrt(P_[0][0] > P_[1][1] ? P_[0][0] : P_[1][1]); }
void SignalPilot::update(double z, double t, double pan, double tilt, const Mount& m) {
  predict(t);
  Vec3 a, b; axes(a, b);
  auto h = [&](double u, double v) {
    const Vec3 d = d0_ + a * std::tan(clampd(u, -1.2, 1.2)) + b * std::tan(clampd(v, -1.2, 1.2));
    double az, el; m.offset(d, pan, tilt, az, el);
    return -beamLoss(cfg_, az, el);
  };
  const double e = 0.1 * D2R, h0 = h(x_[0], x_[1]);
  const double H[5] = {(h(x_[0] + e, x_[1]) - h(x_[0] - e, x_[1])) / (2 * e),
                       (h(x_[0], x_[1] + e) - h(x_[0], x_[1] - e)) / (2 * e), 0, 0, 1};
  double PH[5], S = square(cfg_.rssiSigma);
  for (int i = 0; i < 5; ++i) { PH[i] = 0; for (int k = 0; k < 5; ++k) PH[i] += P_[i][k] * H[k]; }
  for (int i = 0; i < 5; ++i) S += H[i] * PH[i];
  const double y = z - (x_[4] + h0);
  if (y * y > 9 * S) S = y * y / 9;
  for (int i = 0; i < 5; ++i) x_[i] += PH[i] / S * y;
  for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) P_[i][j] -= PH[i] * PH[j] / S;
}
}  // namespace tc
