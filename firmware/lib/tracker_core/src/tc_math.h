// Small maths helpers. All angles in the core are radians, all lengths metres,
// all times seconds on the tracker's own clock.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstddef>

namespace tc {

constexpr double kPi = 3.14159265358979323846;
constexpr double D2R = kPi / 180.0;
constexpr double R2D = 180.0 / kPi;

inline double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline double square(double x) { return x * x; }
// Wrap to (-pi, pi]
inline double wrapPi(double a) {
  a = std::fmod(a + kPi, 2 * kPi);
  if (a <= 0) a += 2 * kPi;
  return a - kPi;
}

struct Vec3 {
  double x = 0, y = 0, z = 0;
  Vec3 operator+(const Vec3& b) const { return {x + b.x, y + b.y, z + b.z}; }
  Vec3 operator-(const Vec3& b) const { return {x - b.x, y - b.y, z - b.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  double dot(const Vec3& b) const { return x * b.x + y * b.y + z * b.z; }
  Vec3 cross(const Vec3& b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
  double norm() const { return std::sqrt(dot(*this)); }
  Vec3 unit() const { double n = norm(); return n > 1e-12 ? (*this) * (1.0 / n) : Vec3{0, 1, 0}; }
};

// Rotation about the vertical, positive counter-clockwise seen from above.
inline Vec3 rotZ(const Vec3& v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}
// Rotation about the tilt axis (x), positive nose up.
inline Vec3 rotX(const Vec3& v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {v.x, c * v.y - s * v.z, s * v.y + c * v.z};
}
// Smallest rotation that carries straight up (0,0,1) onto the unit vector u.
inline Vec3 rotUpTo(const Vec3& v, const Vec3& u) {
  const Vec3 k{-u.y, u.x, 0};  // up x u
  const Vec3 kv = k.cross(v);
  return v + kv + k.cross(kv) * (1.0 / (1.0 + u.z));
}

// Solve A x = b in place (Gauss elimination with pivoting). Returns false if singular.
template <int N>
bool solve(double (&A)[N][N], double (&b)[N]) {
  for (int c = 0; c < N; ++c) {
    int p = c;
    for (int r = c + 1; r < N; ++r)
      if (std::fabs(A[r][c]) > std::fabs(A[p][c])) p = r;
    if (std::fabs(A[p][c]) < 1e-14) return false;
    if (p != c) {
      for (int k = 0; k < N; ++k) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
      double t = b[c]; b[c] = b[p]; b[p] = t;
    }
    for (int r = c + 1; r < N; ++r) {
      const double f = A[r][c] / A[c][c];
      for (int k = c; k < N; ++k) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int r = N - 1; r >= 0; --r) {
    for (int k = r + 1; k < N; ++k) b[r] -= A[r][k] * b[k];
    b[r] /= A[r][r];
  }
  return true;
}

}  // namespace tc
