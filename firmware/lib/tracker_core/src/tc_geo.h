#pragma once
#include "tc_math.h"
namespace tc {
struct Geodetic { double lat = 0, lon = 0, h = 0; };  // rad, rad, metres above the ellipsoid
Vec3 toEcef(const Geodetic& g);
Geodetic fromEcef(const Vec3& e);

// Local east-north-up frame around a fixed origin. Exact, no flat-earth shortcut.
class LocalFrame {
 public:
  void set(const Geodetic& origin);
  void setEcef(const Vec3& origin) { set(fromEcef(origin)); }
  Vec3 toEnu(const Geodetic& g) const;
  bool valid() const { return valid_; }
  const Geodetic& origin() const { return g0_; }
 private:
  Geodetic g0_; Vec3 e0_; double sLat_ = 0, cLat_ = 1, sLon_ = 0, cLon_ = 1; bool valid_ = false;
};
}  // namespace tc
