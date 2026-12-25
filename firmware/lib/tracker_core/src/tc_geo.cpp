#include "tc_geo.h"
namespace tc {
static constexpr double A = 6378137.0, F = 1.0 / 298.257223563, E2 = F * (2 - F);

Vec3 toEcef(const Geodetic& g) {
  const double s = std::sin(g.lat), c = std::cos(g.lat);
  const double n = A / std::sqrt(1 - E2 * s * s);
  return {(n + g.h) * c * std::cos(g.lon), (n + g.h) * c * std::sin(g.lon), (n * (1 - E2) + g.h) * s};
}

Geodetic fromEcef(const Vec3& e) {
  const double p = std::hypot(e.x, e.y);
  double lat = std::atan2(e.z, p * (1 - E2)), n = A;
  for (int i = 0; i < 8; ++i) {
    const double s = std::sin(lat);
    n = A / std::sqrt(1 - E2 * s * s);
    lat = std::atan2(e.z + E2 * n * s, p);
  }
  const double s = std::sin(lat), c = std::cos(lat);
  // This height formula stays accurate at every latitude.
  const double h = p * c + e.z * s - A * std::sqrt(1 - E2 * s * s);
  return {lat, std::atan2(e.y, e.x), h};
}

void LocalFrame::set(const Geodetic& o) {
  g0_ = o; e0_ = toEcef(o);
  sLat_ = std::sin(o.lat); cLat_ = std::cos(o.lat); sLon_ = std::sin(o.lon); cLon_ = std::cos(o.lon);
  valid_ = true;
}

Vec3 LocalFrame::toEnu(const Geodetic& g) const {
  const Vec3 d = toEcef(g) - e0_;
  return {-sLon_ * d.x + cLon_ * d.y,
          -sLat_ * cLon_ * d.x - sLat_ * sLon_ * d.y + cLat_ * d.z,
           cLat_ * cLon_ * d.x + cLat_ * sLon_ * d.y + sLat_ * d.z};
}
}  // namespace tc
