// The whole tracker, without any hardware. A board or a simulator only has to
//   call fast() 1000 times a second with the sensor readings and drive the steppers,
//   call slow() about 100 times a second,
//   pass in bytes from the telemetry link and the GNSS receiver, and signal readings.
// fast() may interrupt slow(). All other functions belong to the same thread as slow().
#pragma once
#include "tc_axis.h"
#include "tc_calib.h"
#include "tc_estimator.h"
#include "tc_geo.h"
#include "tc_gnss.h"
#include "tc_mavlink.h"
#include "tc_planner.h"
#include "tc_signal.h"

namespace tc {

enum class Mode : uint8_t { IDLE, WAIT_BASE, LEVEL, WAIT_PAD, SCAN, TRACK, SIGNAL_ONLY, HOLD, MANUAL, FAULT };
const char* modeName(Mode m);

struct Sensors {
  double pan = 0, tilt = 0;            // encoder angles at the output shafts, rad (pan already unwrapped)
  Vec3 gyro;                           // rad/s, x = tilt axis, y = beam, z = up
  Vec3 accel;                          // g
  double panSteps = 0, tiltSteps = 0;  // step counters as output angles, rad
};
struct Drive { double pan = 0, tilt = 0; bool enable = false; };

struct Calibration { Vec3 up{0, 0, 1}; double tiltZero = 0, north = 0; bool level = false, heading = false; };

struct Status {
  Mode mode; const char* note;
  double pan, tilt, panErr, tiltErr;                 // rad
  double range, elevation, bearing;                  // drone, from the last fix
  int fixType; double telemetryAge, delay, roundTrip; bool clockSynced;
  double rssi, rssiAge, trimNorth, trimTilt, trimDelay, trimSigma, dither;
  uint32_t skipsPan, skipsTilt; int largeMoves;
};

class Tracker {
 public:
  using SendFn = void (*)(void* ctx, const uint8_t* data, size_t len);
  Tracker(const Config& cfg, SendFn uplink, void* ctx);

  // Inputs
  void telemetryByte(uint8_t c, double now);
  void gnssByte(uint8_t c, double now);
  void signal(double dBm, double now, double age = -1);   // age < 0: use cfg.rssiLatency

  // Loops
  Drive fast(const Sensors& s, double now, double dt);
  void slow(double now);

  // Commands
  void begin(double now, bool useStored);     // self-configure, or trust the loaded calibration
  void stop(const char* why = "stopped");     // motors off
  void goTo(double pan, double tilt);         // encoder angles, rad
  void setNorth(double pan, double bearing);  // pan encoder angle that faces a compass bearing
  void fault(const char* why);

  const Calibration& calibration() const { return cal_; }
  void loadCalibration(const Calibration& c) { cal_ = c; applyCal(); }
  bool calibrationChanged() { bool c = calDirty_; calDirty_ = false; return c; }
  Status status(double now) const;
  Mode mode() const { return mode_; }

  // Open for the simulator and the tests
  const DroneEstimator& estimator() const { return est_; }
  const AlignFilter& align() const { return align_; }
  const GnssBase& gnss() const { return gnss_; }
  const MavParser& mav() const { return mav_; }
  const Mount& mount() const { return mount_; }
  bool useTimesync = true;                     // off only to test the fall-back

 private:
  struct Refs { AxisRef pan, tilt; double t = 0; bool enable = false; };
  void enter(Mode m, double now, const char* note = "");
  void applyCal();
  Mount trimmed() const;
  Sensors snapshot() const;
  void onMav(double now);
  void link(double now);
  void runLevel(double now, double dt);
  void runWaitPad(double now, double dt);
  void runScan(double now, double dt);
  void runTrack(double now, double dt);
  void publish(double now, bool enable, double ditherAz = 0, double ditherEl = 0, double cosEl = 1, double w = 0);
  bool encoderAt(double t, double& pan, double& tilt) const;

  Config cfg_; SendFn send_; void* ctx_;
  MavParser mav_; MavWriter out_; GnssBase gnss_; ClockSync clock_; LocalFrame frame_;
  DroneEstimator est_; AlignFilter align_; SignalPilot pilot_; Planner plan_;
  AxisLoop panLoop_, tiltLoop_;
  Mount mount_; Calibration cal_; bool calDirty_ = false;

  Mode mode_ = Mode::IDLE; double tMode_ = 0; const char* note_ = "";
  Refs refs_[2]; volatile int live_ = 0; bool running_ = false;
  Sensors sens_; volatile uint32_t seq_ = 0;
  double lastSlow_ = -1;

  // telemetry
  uint8_t droneSys_ = 0; int fixType_ = 0; double undulation_ = 0; bool haveUnd_ = false;
  double lastTelem_ = -1e9, lastDelay_ = 0, tSync_ = -1e9, tBeat_ = -1e9, tAsk_ = -1e9; int64_t askStamp_ = 0;
  int syncCount_ = 0; bool wasSynced_ = false; Vec3 baseSet_;
  // signal
  double rssi_ = -120, lastRssi_ = -1e9; bool rssiNew_ = false; double rssiTaken_ = 0;
  // self-configuration
  LevelFit level_; int pose_ = 0; double tPose_ = 0; Vec3 accSum_; int accN_ = 0;
  Vec3 padSum_; int padN_ = 0; Vec3 padRef_; double tStill_ = 0, lastPadFix_ = 0; Vec3 pad_;
  SweepFit sweep_; int phase_ = 0; double scanMid_ = 0, scanPos_ = 0; int retries_ = 0;
  // tracking
  double farOff_ = 0; int autoRetries_ = 0;
  double dither_ = 0, phaseD_ = 0; double manPan_ = 0, manTilt_ = 0; bool configured_ = false;
  static constexpr int kHist = 128; double hT_[kHist], hP_[kHist], hE_[kHist]; int hAt_ = 0;
};
}  // namespace tc
