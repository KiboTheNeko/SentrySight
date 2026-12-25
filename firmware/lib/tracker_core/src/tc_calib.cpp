#include "tc_calib.h"
namespace tc {
void LevelFit::add(double p, double t, const Vec3& a) {
  if (n_ < kMax) { p_[n_] = p; t_[n_] = t; a_[n_++] = a; }
}
bool LevelFit::solve(Vec3& up, double& tz, double& rms) const {
  if (n_ < 6) return false;
  double x[6] = {};  // lean x, lean y, tilt zero, bias x y z
  auto model = [&](const double* q, int i) {
    const Vec3 u{q[0], q[1], std::sqrt(1 - q[0] * q[0] - q[1] * q[1])};
    return rotX(rotZ(u, -p_[i]), -(t_[i] - q[2])) + Vec3{q[3], q[4], q[5]};
  };
  for (int it = 0; it < 12; ++it) {
    double A[6][6] = {}, b[6] = {};
    for (int i = 0; i < n_; ++i) {
      const Vec3 e = a_[i] - model(x, i);
      Vec3 J[6];
      for (int k = 0; k < 6; ++k) {
        double q[6]; for (int m = 0; m < 6; ++m) q[m] = x[m];
        q[k] += 1e-5; const Vec3 hi = model(q, i); q[k] -= 2e-5;
        J[k] = (hi - model(q, i)) * (1 / 2e-5);
      }
      for (int r = 0; r < 6; ++r) { b[r] += J[r].dot(e); for (int c = 0; c < 6; ++c) A[r][c] += J[r].dot(J[c]); }
    }
    if (!tc::solve(A, b)) return false;
    double mv = 0;
    for (int k = 0; k < 6; ++k) { x[k] += b[k]; mv += std::fabs(b[k]); }
    if (std::fabs(x[0]) > 0.5 || std::fabs(x[1]) > 0.5) return false;
    if (mv < 1e-10) break;
  }
  double s = 0;
  for (int i = 0; i < n_; ++i) { const Vec3 e = a_[i] - model(x, i); s += e.dot(e); }
  rms = std::sqrt(s / (3 * n_));
  up = {x[0], x[1], std::sqrt(1 - x[0] * x[0] - x[1] * x[1])}; tz = x[2];
  return true;
}

bool SweepFit::coarsePeak(double& pan, double& height) const {
  if (n_ < 30) return false;
  double best = -1e9, sum = 0; int bi = 0;
  for (int i = 0; i < n_; ++i) {
    double s = 0; int m = 0;
    for (int k = i - 2; k <= i + 2; ++k) if (k >= 0 && k < n_) { s += r_[k]; ++m; }
    s /= m; sum += r_[i];
    if (s > best) { best = s; bi = i; }
  }
  pan = p_[bi]; height = best - sum / n_;
  return height > 6;
}

bool SweepFit::finePeak(const Config& c, double cosEl, double& pan, double& sig) const {
  if (n_ < 20) return false;
  // Start at the average position of the strongest fifth, then fit a parabola near it, twice.
  double hi = -1e9; for (int i = 0; i < n_; ++i) if (r_[i] > hi) hi = r_[i];
  double w = 0, m = 0;
  for (int i = 0; i < n_; ++i) { const double g = std::pow(10, (r_[i] - hi) / 5); w += g; m += g * p_[i]; }
  m /= w;
  const double half = c.beamAz / (cosEl > 0.3 ? cosEl : 0.3);
  double x[3] = {}, s2 = 0, inv11 = 0;
  for (int it = 0; it < 2; ++it) {
    double A[3][3] = {}, b[3] = {}, M[3][3]; int k = 0;
    for (int i = 0; i < n_; ++i) {
      const double u = (p_[i] - m) / half;
      if (std::fabs(u) > 1.0) continue;
      const double f[3] = {1, u, u * u}; ++k;
      for (int r = 0; r < 3; ++r) { b[r] += f[r] * r_[i]; for (int q = 0; q < 3; ++q) A[r][q] += f[r] * f[q]; }
    }
    if (k < 12) return false;
    for (int r = 0; r < 3; ++r) for (int q = 0; q < 3; ++q) M[r][q] = A[r][q];
    if (!tc::solve(M, b)) return false;
    for (int r = 0; r < 3; ++r) x[r] = b[r];
    if (x[2] > -3) return false;                 // the CPE710 beam gives about -12 here
    s2 = 0;
    for (int i = 0; i < n_; ++i) {
      const double u = (p_[i] - m) / half;
      if (std::fabs(u) <= 1.0) s2 += square(r_[i] - x[0] - x[1] * u - x[2] * u * u);
    }
    s2 /= k - 3; inv11 = 1 / A[1][1];
    const double du = -x[1] / (2 * x[2]);
    if (std::fabs(du) > 1) return false;
    m += du * half;
  }
  pan = m; sig = std::sqrt(s2 * inv11) / (2 * std::fabs(x[2])) * half;
  return true;
}

double northFromPan(const Mount& m, const Vec3& enu, double pan) {
  Mount k = m; k.north = std::atan2(-enu.x, enu.y) - pan;
  for (int i = 0; i < 20; ++i) {
    const Vec3 d = k.toMast(enu);
    k.north += wrapPi(std::atan2(-d.x, d.y) - pan);
  }
  return wrapPi(k.north);
}
}  // namespace tc
