// Turns a drone position into directions the motors understand, and back.
#pragma once
#include "tc_math.h"
namespace tc {
struct Mount {
  Vec3 up{0, 0, 1};        // straight up, in the mast's own frame (mast lean)
  double north = 0;        // true bearing (counter-clockwise from north) of the pan encoder zero
  double tiltZero = 0;     // tilt encoder reading when the panel is level
  Vec3 antenna;            // GNSS antenna from the axis crossing, mast frame

  // enu = drone relative to the GNSS antenna. Result is relative to the axis crossing.
  Vec3 toMast(const Vec3& enu) const { return rotUpTo(rotZ(enu, -north), up) + antenna; }
  // Which way the panel looks for given encoder angles.
  Vec3 boresight(double pan, double tilt) const {
    const double t = tilt - tiltZero, c = std::cos(t);
    return {-std::sin(pan) * c, std::cos(pan) * c, std::sin(t)};
  }
  // Error of the direction d seen from the panel: az to the left, el upwards.
  void offset(const Vec3& d, double pan, double tilt, double& az, double& el) const {
    const Vec3 b = rotX(rotZ(d, -pan), -(tilt - tiltZero));
    az = std::atan2(-b.x, b.y); el = std::atan2(b.z, std::hypot(b.x, b.y));
  }
};
}  // namespace tc
