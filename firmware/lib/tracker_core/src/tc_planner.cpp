#include "tc_planner.h"
namespace tc {
double bestTilt(const Vec3& d, double pan) {
  double t = std::atan2(d.z, -d.x * std::sin(pan) + d.y * std::cos(pan));
  return t < -kPi / 2 ? t + 2 * kPi : t;   // beyond 180: over the top and below level
}
// Trapezoid-style move with acceleration and speed limits.
void profile(AxisRef& r, double target, double rate, double accel, double dt) {
  const double e = target - r.pos;
  const double v = clampd((e > 0 ? 1 : -1) * std::sqrt(2 * 0.7 * accel * std::fabs(e)), -rate, rate);
  const double want = std::fabs(e) < accel * dt * dt ? e / dt : clampd(v, -std::fabs(e) / dt, std::fabs(e) / dt);
  const double nv = r.vel + clampd(want - r.vel, -accel * dt, accel * dt);
  r.acc = (nv - r.vel) / dt; r.vel = nv; r.pos += nv * dt;
}

// The linear plan does not know the acceleration limit, so on a large turn it would brake too late.
// Cap the closing speed at what can still be stopped in the remaining angle.
static double brakeCap(double u, double p, double v, double tgt, double tgtRate, double acc, double T) {
  const double e = tgt - (p + v * T), lim = std::sqrt(2 * 0.7 * acc * std::fabs(e)) + 2 * D2R;
  const double rel = v + u * T - tgtRate;
  if (e > 0 && rel > lim) u = (tgtRate + lim - v) / T;
  if (e < 0 && rel < -lim) u = (tgtRate - lim - v) / T;
  return clampd(u, -acc, acc);
}

double Planner::tryPath(const double* tgt, const double* w, const Vec3 (&d)[kN + 1], double tz, double& u0) {
  // Linear-quadratic tracking of tgt by a double integrator, solved backwards in time.
  // V(x) = x'Sx + 2 s'x  with x = [position, rate], relative to tgt[0].
  const double rho = 1.0 / 5000, T = kDt, B0 = T * T / 2, B1 = T;
  double S00 = 5 * w[kN], S01 = 0, S11 = 1e-3, s0 = -5 * w[kN] * (tgt[kN] - tgt[0]), s1 = 0;
  double K0[kN], K1[kN], k[kN];
  for (int j = kN - 1; j >= 0; --j) {
    const double a0 = S00 * B0 + S01 * B1, a1 = S01 * B0 + S11 * B1;       // S B
    const double R = rho + B0 * a0 + B1 * a1;
    const double g0 = a0, g1 = a0 * T + a1;                                // B'S A
    K0[j] = g0 / R; K1[j] = g1 / R; k[j] = (B0 * s0 + B1 * s1) / R;
    const double A00 = S00, A01 = S00 * T + S01, A11 = S00 * T * T + 2 * S01 * T + S11;  // A'S A
    const double n0 = s0 - g0 * k[j], n1 = s0 * T + s1 - g1 * k[j];
    S00 = A00 - g0 * K0[j] + w[j]; S01 = A01 - g0 * K1[j]; S11 = A11 - g1 * K1[j] + 1e-4;
    s0 = n0 - w[j] * (tgt[j] - tgt[0]); s1 = n1;
  }
  // Play it forward with the real limits and score the true beam miss.
  double p = pan_.pos, v = pan_.vel, th = tilt_.pos - tz, cost = 0;
  for (int j = 0; j <= kN; ++j) {
    const double want = bestTilt(d[j], p);
    if (j > 0) th += clampd(want - th, -cfg_.tilt.rateMax * T, cfg_.tilt.rateMax * T);
    th = clampd(th, cfg_.tilt.posMin - tz, cfg_.tilt.posMax - tz);
    const double c = std::cos(th);
    const double dot = d[j].x * (-std::sin(p) * c) + d[j].y * std::cos(p) * c + d[j].z * std::sin(th);
    const double missDeg = std::acos(clampd(dot, -1, 1)) * R2D;
    // Beyond the beam everything is equally lost, so a big move is paid for by its duration.
    cost += (missDeg < 15 ? square(missDeg) : 225 + missDeg) * (j == kN ? 4 : 1);
    // Ending within 12 deg of a tilt stop on the flipped side, or against a stop, leads to losing the
    // drone as it comes down: a flipped panel cannot look below its own horizon. Charge enough for
    // that to make turning round pay off now, before the last metres of the landing.
    const double hi = cfg_.tilt.posMax - tz - 12 * D2R, lo = cfg_.tilt.posMin - tz - 2 * D2R;
    if (j == kN && (want > hi || want < lo)) cost += 25000;
    const double over = std::fabs(p) - (cfg_.pan.posMax - 10 * D2R);
    if (over > 0) cost += 400 * over * R2D;
    cost += 3 * square(p / cfg_.pan.posMax);     // prefer an unwound cable when it costs nothing
    if (th > kPi / 2 + 5 * D2R) cost += 1.5;   // and the normal side, so landings need no late turn
    if (j == kN) break;
    double u = -(K0[j] * (p - tgt[0]) + K1[j] * v + k[j]);
    u = clampd(u, -cfg_.pan.accelMax, cfg_.pan.accelMax);
    if (w[j] > 0.02) u = brakeCap(u, p, v, tgt[j], (tgt[j + 1] - tgt[j]) / T, cfg_.pan.accelMax, T);
    const double nv = clampd(v + u * T, -cfg_.pan.rateMax, cfg_.pan.rateMax);
    u = (nv - v) / T;
    if (j == 0) u0 = u;
    p += v * T + 0.5 * u * T * T; v = nv;
  }
  return cost;
}

void Planner::step(const Vec3 (&d)[kN + 1], const Vec3& soon, double ahead, double tz, double dt) {
  double psi[kN + 1], w[kN + 1];
  int top = 0; double zTop = -1;
  for (int j = 0; j <= kN; ++j) {
    psi[j] = std::atan2(-d[j].x, d[j].y);
    if (j) psi[j] = psi[j - 1] + wrapPi(psi[j] - psi[j - 1]);
    w[j] = d[j].x * d[j].x + d[j].y * d[j].y + 1e-5;
    if (d[j].z > zTop) { zTop = d[j].z; top = j; }
  }
  const bool overhead = zTop > 0.80 && top > 0 && top < kN;
  // Keep half-turn numbering tied to the current pan so that 'branch' stays meaningful.
  const int k0 = int(std::lround((pan_.pos - psi[0]) / kPi));
  double best = 1e18, bestU = 0, bestT = 0, bestR = 0, bestG = 0;
  double tgt[kN + 1];
  for (int k = k0 - 3; k <= k0 + 3; ++k)
    for (int turn = 0; turn < (overhead ? 3 : 1); ++turn) {
      const double jump = turn == 0 ? 0 : (turn == 1 ? kPi : -kPi);
      for (int j = 0; j <= kN; ++j) tgt[j] = psi[j] + k * kPi + (j >= top && turn ? jump : 0);
      if (std::fabs(tgt[0]) > cfg_.pan.posMax + 60 * D2R) continue;
      double u = 0, c = tryPath(tgt, w, d, tz, u);
      // Stay with the last decision unless another is clearly better.
      if (have_ && std::fabs(tgt[kN] - goal_) > kPi / 2) c += kSwitch;
      if (c < best) { bestG = tgt[kN]; best = c; bestU = u; bestT = tgt[0]; bestR = (tgt[1] - tgt[0]) / kDt; }
    }
  if (have_ && std::fabs(bestG - goal_) > kPi / 2) ++largeMoves;   // changes of plan
  goal_ = bestG; have_ = true;

  if (w[0] > 0.02) bestU = brakeCap(bestU, pan_.pos, pan_.vel, bestT, bestR, cfg_.pan.accelMax, dt);
  const double lim = 5 * D2R;                    // soft brake before the cable stop
  if (pan_.pos > cfg_.pan.posMax - lim && pan_.vel > 0) bestU = -cfg_.pan.accelMax;
  if (pan_.pos < cfg_.pan.posMin + lim && pan_.vel < 0) bestU = cfg_.pan.accelMax;
  const double nv = clampd(pan_.vel + bestU * dt, -cfg_.pan.rateMax, cfg_.pan.rateMax);
  pan_.acc = (nv - pan_.vel) / dt;
  pan_.pos = clampd(pan_.pos + 0.5 * (pan_.vel + nv) * dt, cfg_.pan.posMin, cfg_.pan.posMax);
  pan_.vel = nv;

  // Tilt follows exactly for whatever pan is doing, inside its own limits.
  const double now = clampd(bestTilt(d[0], pan_.pos) + tz, cfg_.tilt.posMin, cfg_.tilt.posMax);
  const double nxt = clampd(bestTilt(soon, pan_.pos + pan_.vel * ahead) + tz, cfg_.tilt.posMin, cfg_.tilt.posMax);
  double ff = clampd((nxt - now) / ahead, -cfg_.tilt.rateMax, cfg_.tilt.rateMax);
  const double e = now - (tilt_.pos + tilt_.vel * dt);
  const double catchUp = clampd((e > 0 ? 1 : -1) * std::fmin(20 * std::fabs(e), std::sqrt(1.2 * cfg_.tilt.accelMax * std::fabs(e))),
                                -cfg_.tilt.rateMax, cfg_.tilt.rateMax);
  const double wantV = clampd(ff + catchUp, -cfg_.tilt.rateMax, cfg_.tilt.rateMax);
  const double dv = clampd(wantV - tilt_.vel, -cfg_.tilt.accelMax * dt, cfg_.tilt.accelMax * dt);
  tilt_.acc = dv / dt; tilt_.pos += (tilt_.vel + 0.5 * dv) * dt; tilt_.vel += dv;
  tilt_.pos = clampd(tilt_.pos, cfg_.tilt.posMin, cfg_.tilt.posMax);

  const double c = std::cos(tilt_.pos - tz);
  miss_ = std::acos(clampd(d[0].dot({-std::sin(pan_.pos) * c, std::cos(pan_.pos) * c, std::sin(tilt_.pos - tz)}), -1, 1));
}

void Planner::moveTo(double pan, double tilt, double panRate, double dt) {
  profile(pan_, clampd(pan, cfg_.pan.posMin, cfg_.pan.posMax), panRate, cfg_.pan.accelMax * 0.5, dt);
  profile(tilt_, clampd(tilt, cfg_.tilt.posMin, cfg_.tilt.posMax), cfg_.tilt.rateMax, cfg_.tilt.accelMax * 0.5, dt);
  have_ = false; miss_ = 0;
}
}  // namespace tc
