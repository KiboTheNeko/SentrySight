// Self-configuration: mast lean and tilt zero from gravity, north from a signal sweep.
#pragma once
#include "tc_config.h"
#include "tc_mount.h"
namespace tc {

class LevelFit {
 public:
  void clear() { n_ = 0; }
  void add(double pan, double tilt, const Vec3& accelG);
  // Solves lean, tilt zero and accelerometer bias together. rms in g.
  bool solve(Vec3& up, double& tiltZero, double& rms) const;
  int count() const { return n_; }
 private:
  static constexpr int kMax = 24;
  double p_[kMax], t_[kMax]; Vec3 a_[kMax]; int n_ = 0;
};

class SweepFit {
 public:
  void clear() { n_ = 0; }
  void add(double pan, double dBm) { if (n_ < kMax) { p_[n_] = pan; r_[n_++] = dBm; } }
  int count() const { return n_; }
  bool coarsePeak(double& pan, double& height) const;                // strongest smoothed direction
  bool finePeak(const Config& c, double cosEl, double& pan, double& sigma) const;  // parabola fit
 private:
  static constexpr int kMax = 1200;
  double p_[kMax], r_[kMax]; int n_ = 0;
};

// North offset that makes the drone at 'enu' appear at pan-encoder angle 'pan'.
double northFromPan(const Mount& m, const Vec3& enu, double pan);
}  // namespace tc
