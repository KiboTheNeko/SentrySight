// Where is the drone now? Clock sync measures how old each fix is, and a Kalman
// filter per axis smooths the fix and carries it forward to the present.
#pragma once
#include "tc_config.h"
namespace tc {

// Relates the autopilot's boot clock to ours. SkyLock tried to learn the
// telemetry delay from signal strength and could not. ArduPilot and PX4 answer MAVLink
// TIMESYNC requests, which measures it directly.
class ClockSync {
 public:
  // One reply: sent and received on our clock, remote = the drone's clock in the reply.
  void onReply(double sent, double received, double remote);
  // Every stamped message, so jitter can be removed even when nobody answers TIMESYNC.
  void onStamp(double received, double remote);
  // When was a message with this remote stamp captured, on our clock?
  double toLocal(double remote, double assumedDelay) const;
  bool synced(double now) const { return n_ >= 4 && now - lastReply_ < 30; }
  double roundTrip() const { return bestRtt_; }
  void reset() { n_ = 0; at_ = 0; bestRtt_ = 0; lastReply_ = -1e9; minValid_ = false; }
 private:
  static constexpr int kN = 24;
  double off_[kN], rtt_[kN]; int n_ = 0, at_ = 0;
  double bestOff_ = 0, bestRtt_ = 0, lastReply_ = -1e9;
  double minOff_ = 0, prevMin_ = 0, winStart_ = 0; bool minValid_ = false;
};

// Position, velocity, acceleration on one axis.
class AxisFilter {
 public:
  void reset(double p, double v, double sp, double sv);
  void predict(double dt, double q, double tau);
  // Returns the squared innovation in sigmas. Outliers are down-weighted.
  double update(int state, double z, double r);
  double at(double h, double tau) const;
  double velAt(double h, double tau) const;
  double x[3] = {}, P[3][3] = {};
};

class DroneEstimator {
 public:
  explicit DroneEstimator(const Config& c) : cfg_(c) {}
  void update(double tFix, const Vec3& pos, const Vec3& vel, int fixType);
  Vec3 posAt(double t) const;
  Vec3 velAt(double t) const;
  double posSigma() const;
  bool valid() const { return valid_; }
  double lastFix() const { return t_; }
  void reset() { valid_ = false; }
 private:
  const Config& cfg_; AxisFilter ax_[3]; double t_ = 0; bool valid_ = false; int bad_ = 0;
};
}  // namespace tc
