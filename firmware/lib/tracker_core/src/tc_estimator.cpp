#include "tc_estimator.h"
namespace tc {

void ClockSync::onReply(double sent, double received, double remote) {
  const double rtt = received - sent;
  if (rtt < 0 || rtt > 2.0) return;
  const double off = 0.5 * (sent + received) - remote;  // local = remote + off
  if (n_ > 0 && std::fabs(off - bestOff_) > 1.0) reset();   // the drone rebooted
  off_[at_] = off; rtt_[at_] = rtt; at_ = (at_ + 1) % kN; if (n_ < kN) ++n_;
  lastReply_ = received;
  // The quickest round trip waited in the fewest queues, so it is the most accurate.
  int b = 0;
  for (int i = 1; i < n_; ++i) if (rtt_[i] < rtt_[b]) b = i;
  bestOff_ = off_[b]; bestRtt_ = rtt_[b];
}

void ClockSync::onStamp(double received, double remote) {
  const double d = received - remote;
  if (!minValid_ || std::fabs(d - minOff_) > 5.0) {
    minOff_ = prevMin_ = d; winStart_ = received; minValid_ = true; return;
  }
  if (received - winStart_ > 20) { prevMin_ = minOff_; minOff_ = d; winStart_ = received; }
  if (d < minOff_) minOff_ = d;
}

double ClockSync::toLocal(double remote, double assumedDelay) const {
  if (n_ >= 4) return remote + bestOff_;
  return remote + (prevMin_ < minOff_ ? prevMin_ : minOff_) - assumedDelay;
}

void AxisFilter::reset(double p, double v, double sp, double sv) {
  x[0] = p; x[1] = v; x[2] = 0;
  for (auto& r : P) for (double& e : r) e = 0;
  P[0][0] = sp * sp; P[1][1] = sv * sv; P[2][2] = 9;
}

void AxisFilter::predict(double T, double q, double tau) {
  const double f = std::exp(-T / tau), T2 = T * T;
  const double F[3][3] = {{1, T, T2 / 2}, {0, 1, T}, {0, 0, f}};
  const double nx[3] = {x[0] + T * x[1] + T2 / 2 * x[2], x[1] + T * x[2], f * x[2]};
  double A[3][3];
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
    A[i][j] = 0; for (int k = 0; k < 3; ++k) A[i][j] += F[i][k] * P[k][j];
  }
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
    P[i][j] = 0; for (int k = 0; k < 3; ++k) P[i][j] += A[i][k] * F[j][k];
  }
  const double T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  const double Q[3][3] = {{T5 / 20, T4 / 8, T3 / 6}, {T4 / 8, T3 / 3, T2 / 2}, {T3 / 6, T2 / 2, T}};
  for (int i = 0; i < 3; ++i) { x[i] = nx[i]; for (int j = 0; j < 3; ++j) P[i][j] += q * Q[i][j]; }
}

double AxisFilter::update(int s, double z, double r) {
  const double y = z - x[s];
  double S = P[s][s] + r;
  const double g = y * y / S;
  if (g > 16) S += y * y / 16 - S;      // stretch the noise until this is a 4-sigma event
  const double K[3] = {P[0][s] / S, P[1][s] / S, P[2][s] / S};
  const double row[3] = {P[s][0], P[s][1], P[s][2]};
  for (int i = 0; i < 3; ++i) { x[i] += K[i] * y; for (int j = 0; j < 3; ++j) P[i][j] -= K[i] * row[j]; }
  for (int i = 0; i < 3; ++i) for (int j = 0; j < i; ++j) P[i][j] = P[j][i] = 0.5 * (P[i][j] + P[j][i]);
  return g;
}
// The acceleration fades out with time constant tau instead of lasting for ever.
double AxisFilter::at(double h, double tau) const {
  const double f = h > 0 ? std::exp(-h / tau) : 1.0;
  return h > 0 ? x[0] + x[1] * h + x[2] * tau * (h - tau * (1 - f)) : x[0] + x[1] * h + 0.5 * x[2] * h * h;
}
double AxisFilter::velAt(double h, double tau) const {
  return h > 0 ? x[1] + x[2] * tau * (1 - std::exp(-h / tau)) : x[1] + x[2] * h;
}

void DroneEstimator::update(double t, const Vec3& pos, const Vec3& vel, int fix) {
  const double z[3] = {pos.x, pos.y, pos.z}, v[3] = {vel.x, vel.y, vel.z};
  const double sp = fix >= 6 ? 0.03 : fix == 5 ? 0.3 : 1.0;
  const double T = t - t_;
  if (!valid_ || T > 3.0 || T < -1.0 || bad_ >= 5) {
    for (int i = 0; i < 3; ++i) ax_[i].reset(z[i], v[i], sp, cfg_.velSigma);
    t_ = t; valid_ = true; bad_ = 0; return;
  }
  if (T < 1e-3) return;  // repeated or out of order
  double worst = 0;
  for (int i = 0; i < 3; ++i) {
    ax_[i].predict(T, cfg_.jerkDensity, cfg_.accelTau);
    const double g = ax_[i].update(0, z[i], sp * sp);
    ax_[i].update(1, v[i], square(cfg_.velSigma));
    if (g > worst) worst = g;
  }
  bad_ = worst > 36 ? bad_ + 1 : 0;
  t_ = t;
}
Vec3 DroneEstimator::posAt(double t) const {
  const double h = t - t_, k = cfg_.accelTau;
  return {ax_[0].at(h, k), ax_[1].at(h, k), ax_[2].at(h, k)};
}
Vec3 DroneEstimator::velAt(double t) const {
  const double h = t - t_, k = cfg_.accelTau;
  return {ax_[0].velAt(h, k), ax_[1].velAt(h, k), ax_[2].velAt(h, k)};
}
double DroneEstimator::posSigma() const {
  return std::sqrt((ax_[0].P[0][0] + ax_[1].P[0][0] + ax_[2].P[0][0]) / 3);
}
}  // namespace tc
