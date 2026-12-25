// The SentrySight ground tracker as a Gazebo system.
//
// Runs the firmware's own control core (firmware/lib/tracker_core) at 1 kHz against Gazebo's physics:
//   Gazebo -> joint angles, drone position        core -> step counts -> geared stepper -> joint torque
//   PX4 (MAVLink over UDP) -> delayed radio link -> core, and back
//   drone position + antenna direction -> CPE710 beam model -> signal strength -> core
// It also writes flight.csv and events.csv, sends a status line over UDP and publishes gz topics.
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include "geared_stepper.h"
#include "tc_tracker.h"

namespace sentrysight {
using namespace tc;

struct Rng {
  std::mt19937 g; std::normal_distribution<double> n{0, 1}; std::uniform_real_distribution<double> u{0, 1};
  double gauss(double s) { return s * n(g); }
  double range(double a, double b) { return a + (b - a) * u(g); }
  double tail(double mean) { return -std::log(1 - range(0, 0.999)) * mean; }
};

struct Packet { double at; std::vector<uint8_t> data; double sent; };

class UdpPort {
 public:
  ~UdpPort() { if (fd_ >= 0) close(fd_); }
  bool open(int port) {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a = local(port);
    return fd_ >= 0 && bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0 && fcntl(fd_, F_SETFL, O_NONBLOCK) == 0;
  }
  ssize_t receive(void* b, size_t n) { return recv(fd_, b, n, 0); }
  void send(int port, const void* b, size_t n) {
    sockaddr_in a = local(port);
    sendto(fd_, b, n, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
  }
 private:
  static sockaddr_in local(int port) {
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(uint16_t(port)); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
  }
  int fd_ = -1;
};

// RTCM 1005: the surveyed position of the tracker's GNSS antenna, as the LG290P sends it.
static std::vector<uint8_t> make1005(const Vec3& e) {
  std::vector<uint8_t> f(25, 0);
  int at = 24;
  auto bits = [&](uint64_t v, int n) { for (int i = n - 1; i >= 0; --i, ++at) f[size_t(at >> 3)] |= uint8_t(((v >> i) & 1) << (7 - (at & 7))); };
  const uint64_t m = (uint64_t(1) << 38) - 1;
  bits(1005, 12); bits(1, 12); bits(0, 6); bits(0xF, 4);
  bits(uint64_t(std::llround(e.x * 1e4)) & m, 38); bits(0, 2);
  bits(uint64_t(std::llround(e.y * 1e4)) & m, 38); bits(0, 2);
  bits(uint64_t(std::llround(e.z * 1e4)) & m, 38);
  f[0] = 0xD3; f[2] = 19;
  const uint32_t c = crc24q(f.data(), 22);
  f[22] = uint8_t(c >> 16); f[23] = uint8_t(c >> 8); f[24] = uint8_t(c);
  return f;
}
static Vec3 toVec(const gz::math::Vector3d& v) { return {v.X(), v.Y(), v.Z()}; }
template <class T> static void put(uint8_t* p, size_t at, T v) { std::memcpy(p + at, &v, sizeof v); }

class TrackerSystem : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  ~TrackerSystem() override { if (csv_) std::fclose(csv_); if (events_) std::fclose(events_); }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override {
    model_ = gz::sim::Model(entity);
    auto num = [&](const char* k, double d) { return sdf->Get<double>(k, d).first; };
    auto flag = [&](const char* k, bool d) { return sdf->Get<bool>(k, d).first; };
    auto str = [&](const char* k, const char* d) { return sdf->Get<std::string>(k, d).first; };

    droneName_ = str("drone_model", "x500_0");
    rng_.g.seed(unsigned(num("seed", 1)));
    // What the tracker is not told
    tiltZero_ = num("tilt_zero_deg", 0) * D2R; beamSkew_ = num("beam_skew_deg", 0) * D2R;
    startPan_ = num("start_pan_deg", 0) * D2R; startTilt_ = num("start_tilt_deg", 10) * D2R;
    accBias_ = {rng_.gauss(0.01), rng_.gauss(0.01), rng_.gauss(0.01)};
    gyroBias_ = {rng_.gauss(0.005), rng_.gauss(0.005), rng_.gauss(0.005)};
    encWave_ = rng_.range(0.01, 0.05) * D2R; encPhase_ = rng_.range(0, 6);
    // Radio
    trueBeam_.beamAz = num("beam_az_deg", 7) * D2R; trueBeam_.beamEl = num("beam_el_deg", 9) * D2R;
    const double fspl1m = 20 * std::log10(num("freq_mhz", 5500)) - 27.55;
    power1m_ = num("tx_power_dbm", 20) + num("antenna_gain_dbi", 23) + num("drone_gain_dbi", 5) - num("losses_db", 0) - fspl1m;
    fadeSigma_ = num("fading_db", 1.5); minSignal_ = num("min_signal_dbm", -75);
    signalWorks_ = flag("signal_works", true); signalLatency_ = rng_.range(0.2, 0.4);
    delayDown_ = num("delay_down", 0.15); delayUp_ = num("delay_up", 0.05); jitter_ = num("jitter", 0.02);
    rtk_ = flag("rtk", true);
    cutAt_ = num("cut_at", -1); cutFor_ = num("cut_for", 0);
    // Wind on the panel. The drone feels the world's <wind> through its rotors.
    wind_ = num("wind", 5); windDir_ = num("wind_dir_deg", 0) * D2R; windGain_ = num("wind_gain", 1);
    // Ports
    px4Port_ = int(num("px4_port", 14590)); statusPort_ = int(num("status_port", 14600));
    if (!link_.open(int(num("link_port", 14591))) || !console_.open(int(num("command_port", 14601))))
      gzerr << "[SentrySight] UDP port in use: is another simulation still running?" << std::endl;

    Config cfg;
    // Read off the CAD: the firmware's own default is only a placeholder.
    cfg.gnssAntenna = toVec(sdf->Get<gz::math::Vector3d>("gnss_antenna", {0.5, 0, -0.456}).first);
    cfg.minFixForCalibration = rtk_ ? 6 : 3;
    cfg.assumedDelay = num("assumed_delay", cfg.assumedDelay);
    cfg_ = cfg;
    core_ = std::make_unique<Tracker>(cfg, &TrackerSystem::onUplink, this);
    core_->useTimesync = flag("timesync", true);
    autostart_ = flag("autostart", true); stored_ = flag("stored", false);
    storedNorthErr_ = num("stored_north_error_deg", 0) * D2R; storedTiltErr_ = num("stored_tilt_error_deg", 0) * D2R;

    const char* names[] = {"pan_joint", "tilt_joint", "pan_motor_joint", "pan_layshaft_joint", "tilt_motor_joint", "tilt_layshaft_joint"};
    for (int i = 0; i < 6; ++i) {
      joint_[i] = gz::sim::Joint(model_.JointByName(ecm, names[i]));
      if (!joint_[i].Valid(ecm)) { gzerr << "[SentrySight] joint missing: " << names[i] << std::endl; return; }
    }
    joint_[0].EnablePositionCheck(ecm); joint_[1].EnablePositionCheck(ecm);
    joint_[0].EnableVelocityCheck(ecm); joint_[1].EnableVelocityCheck(ecm);
    mast_ = model_.LinkByName(ecm, "mast"); tilt_ = model_.LinkByName(ecm, "tilt");

    const std::string dir = str("log_dir", ".");
    csv_ = std::fopen((dir + "/flight.csv").c_str(), "w"); events_ = std::fopen((dir + "/events.csv").c_str(), "w");
    if (!csv_ || !events_) { gzerr << "[SentrySight] cannot write to " << dir << std::endl; return; }
    std::fprintf(csv_, "t,mode,airborne,link_cut,x,y,z,range_m,los_pan_deg,los_tilt_deg,pan_deg,tilt_deg,az_err_deg,el_err_deg,"
                       "pointing_err_deg,in_beam,beam_loss_db,signal_dbm,signal_reading_dbm,link_ok,telemetry_age_s,"
                       "delay_true_s,delay_est_s,north_err_deg,tilt_err_deg,pan_loop_err_deg,tilt_loop_err_deg,"
                       "pan_cmd_deg,tilt_cmd_deg,slips_pan,slips_tilt,large_moves,dither_deg,wind_mps,gps_err_m\n");
    std::fprintf(events_, "t,event,detail\n");

    pubSignal_ = node_.Advertise<gz::msgs::Double>("/sentrysight/signal_dbm");
    pubError_ = node_.Advertise<gz::msgs::Double>("/sentrysight/pointing_error_deg");
    pubRange_ = node_.Advertise<gz::msgs::Double>("/sentrysight/range_m");
    pubInBeam_ = node_.Advertise<gz::msgs::Boolean>("/sentrysight/in_beam");
    pubStatus_ = node_.Advertise<gz::msgs::StringMsg>("/sentrysight/status");
    pubJoints_ = node_.Advertise<gz::msgs::Model>("/sentrysight/joint_states");
    node_.Subscribe("/sentrysight/command", &TrackerSystem::onCommand, this);
    ready_ = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override {
    if (!ready_ || info.paused) return;
    const double t = std::chrono::duration<double>(info.simTime).count(), dt = std::chrono::duration<double>(info.dt).count();
    if (std::fabs(dt - 1e-3) > 1e-6) {
      if (!warned_) gzerr << "[SentrySight] the world must use max_step_size 0.001, not " << dt << std::endl;
      warned_ = true; return;
    }
    if (k_ == 0) { place(ecm); ++k_; return; }
    if (k_ < 5) { ++k_; return; }                    // let the joint sensors settle
    const auto pv = joint_[0].Position(ecm), tv = joint_[1].Position(ecm);
    const auto pd = joint_[0].Velocity(ecm), td = joint_[1].Velocity(ecm);
    if (!pv || !tv || !pd || !td || pv->empty() || tv->empty() || pd->empty() || td->empty()) return;
    pan_ = (*pv)[0]; tiltJoint_ = (*tv)[0]; panVel_ = (*pd)[0]; tiltVel_ = (*td)[0];

    if (k_ == 5) setUp(ecm);
    findDrone(ecm);
    commands(t);
    if (!started_ && autostart_ && t > 0.5) start(t);
    radio(t);
    truth();
    signal(t);
    control(t, dt, ecm);
    if (k_ % 50 == 0) record(t);
    ++k_;
  }

 private:
  // ---------------------------------------------------------------- set-up
  void place(gz::sim::EntityComponentManager& ecm) {
    joint_[0].ResetPosition(ecm, {startPan_}); joint_[1].ResetPosition(ecm, {startTilt_});
  }
  void setUp(gz::sim::EntityComponentManager& ecm) {
    panDrive_.reset(pan_); tiltDrive_.reset(tiltJoint_ + tiltZero_);
    stepsPan_ = std::round(pan_ / GearedStepper::kStep); stepsTilt_ = std::round((tiltJoint_ + tiltZero_) / GearedStepper::kStep);
    panDrive_.command = stepsPan_ * GearedStepper::kStep; tiltDrive_.command = stepsTilt_ * GearedStepper::kStep;
    // How the mast really stands: what the self-configuration has to find out.
    const auto pose = gz::sim::worldPose(mast_, ecm);
    axis_ = toVec(pose.Pos());
    const auto q = pose.Rot();
    truth_.up = toVec(q.RotateVectorReverse(gz::math::Vector3d::UnitZ));
    // The core writes the mast's attitude as a lean plus a heading; read the heading off one direction.
    const Vec3 y = toVec(q.RotateVector(gz::math::Vector3d::UnitY));
    const Vec3 flat = rotUpTo({0, 1, 0}, {-truth_.up.x, -truth_.up.y, truth_.up.z});
    truth_.north = wrapPi(std::atan2(y.y, y.x) - std::atan2(flat.y, flat.x));
    truth_.tiltZero = tiltZero_;
    // World origin and the base antenna on the globe
    const auto ll = gz::sim::sphericalCoordinates(mast_, ecm);       // lat, lon (deg), altitude of the axis crossing
    if (!ll) { gzerr << "[SentrySight] the world has no spherical_coordinates" << std::endl; return; }
    axisGeo_ = {ll->X() * D2R, ll->Y() * D2R, ll->Z()};
    axisFrame_.set(axisGeo_);
    base_ = moved(axisGeo_, toVec(q.RotateVector({cfg_.gnssAntenna.x, cfg_.gnssAntenna.y, cfg_.gnssAntenna.z})));
  }
  static Geodetic moved(const Geodetic& o, const Vec3& p) {
    const double sl = std::sin(o.lat), cl = std::cos(o.lat), so = std::sin(o.lon), co = std::cos(o.lon);
    return fromEcef(toEcef(o) + Vec3{-so * p.x - sl * co * p.y + cl * co * p.z, co * p.x - sl * so * p.y + cl * so * p.z, cl * p.y + sl * p.z});
  }
  void start(double t) {
    started_ = true;
    if (stored_) {
      Calibration c; c.up = truth_.up; c.tiltZero = truth_.tiltZero + storedTiltErr_; c.north = truth_.north + storedNorthErr_;
      c.level = c.heading = true; core_->loadCalibration(c);
    }
    core_->begin(t, stored_); event(t, "start", stored_ ? "stored calibration" : "self-configuration");
  }
  void findDrone(gz::sim::EntityComponentManager& ecm) {
    if (drone_ == gz::sim::kNullEntity) {
      if (k_ % 100) return;
      const auto m = ecm.EntityByComponents(gz::sim::components::Name(droneName_), gz::sim::components::Model());
      if (m == gz::sim::kNullEntity) return;
      drone_ = gz::sim::Model(m).LinkByName(ecm, "base_link");
      if (drone_ == gz::sim::kNullEntity) return;
      groundZ_ = 1e9; event(double(k_) * 1e-3, "drone", droneName_ + " found");
    }
    dronePos_ = toVec(gz::sim::worldPose(drone_, ecm).Pos());
    haveDrone_ = true;
  }

  // ---------------------------------------------------------------- commands: one text line each
  void onCommand(const gz::msgs::StringMsg& m) { std::lock_guard<std::mutex> l(mutex_); queue_.push_back(m.data()); }
  void commands(double t) {
    char b[256]; ssize_t n;
    std::vector<std::string> todo;
    while ((n = console_.receive(b, sizeof b)) > 0) todo.emplace_back(b, size_t(n));
    { std::lock_guard<std::mutex> l(mutex_); todo.insert(todo.end(), queue_.begin(), queue_.end()); queue_.clear(); }
    for (const auto& line : todo) {
      std::istringstream in(line); std::string c; double x = 0, y = 0; in >> c >> x >> y;
      if (c == "start") { std::string how; std::istringstream i2(line); i2 >> c >> how; if (how == "stored") stored_ = true; start(t); }
      else if (c == "stop") core_->stop();
      else if (c == "goto") core_->goTo(x * D2R, y * D2R + tiltZero_);
      else if (c == "cut") { cutAt_ = t; cutFor_ = x; cutAbsolute_ = true; }
      else if (c == "mark") { event(t, "mark", line.size() > 5 ? line.substr(5) : ""); continue; }
      else { gzwarn << "[SentrySight] unknown command: " << line << std::endl; continue; }
      event(t, "command", line);
    }
  }

  // ---------------------------------------------------------------- telemetry radio
  static void onUplink(void* self, const uint8_t* d, size_t n) { static_cast<TrackerSystem*>(self)->fromCore_.emplace_back(d, d + n); }
  void radio(double t) {
    if (haveDrone_) {
      groundZ_ = std::min(groundZ_, dronePos_.z);
      const bool up = dronePos_.z > groundZ_ + 0.5;
      if (up && !airborne_) { if (tFly_ < 0) tFly_ = t; event(t, "takeoff", ""); }
      if (!up && airborne_) event(t, "landed", "");
      airborne_ = up;
    }
    const double from = cutAbsolute_ ? cutAt_ : tFly_ + cutAt_;
    const bool cut = cutAt_ >= 0 && (cutAbsolute_ || tFly_ >= 0) && t >= from && t < from + cutFor_;
    if (cut != cut_) { event(t, cut ? "link_cut" : "link_back", ""); cut_ = cut; }

    if (!rtk_ && k_ % 100 == 0) {                    // plain GPS: about 0.8 m that wanders over two minutes
      const double f = std::exp(-0.1 / 120);
      gpsWander_ = gpsWander_ * f + Vec3{rng_.gauss(0.8), rng_.gauss(0.8), rng_.gauss(1.2)} * std::sqrt(1 - f * f);
    }
    uint8_t b[2048]; ssize_t n;
    while ((n = link_.receive(b, sizeof b)) > 0) for (ssize_t i = 0; i < n; ++i) if (fromPx4_.feed(b[i]) && !cut) downlink(t);
    for (auto& f : fromCore_) if (!cut) {
      const double at = std::max(t + delayUp_ + rng_.tail(jitter_), lastUp_); lastUp_ = at; up_.push_back({at, std::move(f), t});
    }
    fromCore_.clear();
    while (!up_.empty() && up_.front().at <= t) { link_.send(px4Port_, up_.front().data.data(), up_.front().data.size()); up_.pop_front(); }
    while (!down_.empty() && down_.front().at <= t) {
      const Packet& p = down_.front();
      for (uint8_t c : p.data) core_->telemetryByte(c, t);
      if (p.sent >= 0) {
        lastArrival_ = t; delayTrue_ = t - p.sent;
        delayEst_ = core_->status(t).delay + core_->align().delay();
      }
      down_.pop_front();
    }
    if (t >= next1005_ && base_.lat != 0) { next1005_ = t + 1; for (uint8_t c : make1005(toEcef(base_))) core_->gnssByte(c, t); }
  }
  // One message from PX4 enters the radio. Two of them are touched on the way:
  // PX4's simulated GPS has RTK-sized noise (about 2 cm) but always reports fix type 3. With rtk on the
  // type is relabelled 6 (RTK fixed); with rtk off real plain-GPS errors are added instead.
  void downlink(double t) {
    MavMessage m = fromPx4_.message();
    uint8_t extra; size_t len;
    switch (m.id) {
      case MSG_HEARTBEAT: extra = 50; len = 9; break;
      case MSG_TIMESYNC: extra = 34; len = 16; break;
      case MSG_GPS_RAW_INT: extra = 24; len = 52; if (rtk_ && m.payload[28] == 3) m.payload[28] = 6; break;
      case MSG_GLOBAL_POSITION_INT: {
        extra = 104; len = 28;
        if (!haveDrone_ || base_.lat == 0) break;
        Geodetic g{m.get<int32_t>(4) * 1e-7 * D2R, m.get<int32_t>(8) * 1e-7 * D2R, m.get<int32_t>(12) * 1e-3};
        if (!rtk_) {
          g = moved(g, gpsWander_);
          put(m.payload, 4, int32_t(std::llround(g.lat * R2D * 1e7))); put(m.payload, 8, int32_t(std::llround(g.lon * R2D * 1e7)));
          put(m.payload, 12, int32_t(std::llround(g.h * 1e3)));
        }
        gpsErr_ = (axisFrame_.toEnu(g) - (dronePos_ - axis_)).norm();
        break;
      }
      default: return;
    }
    MavWriter w; w.sysid = m.sysid; w.compid = m.compid;
    uint8_t f[300]; const size_t n = w.frame(f, m.id, m.payload, len, extra);
    const double at = std::max(t + delayDown_ + rng_.tail(jitter_), lastDown_ + double(n) * 10 / 115200); lastDown_ = at;
    down_.push_back({at, {f, f + n}, m.id == MSG_GLOBAL_POSITION_INT ? t : -1});
  }

  // ---------------------------------------------------------------- where is the drone, seen from the antenna
  void truth() {
    if (!haveDrone_) return;
    const Vec3 rel = dronePos_ - axis_;
    range_ = rel.norm();
    const Vec3 dir = rotUpTo(rotZ(rel, -truth_.north), truth_.up);
    truth_.offset(dir, pan_, tiltJoint_ + tiltZero_ - beamSkew_, azErr_, elErr_);
    losPan_ = std::atan2(-dir.x, dir.y); losTilt_ = std::atan2(dir.z, std::hypot(dir.x, dir.y));
    loss_ = beamLoss(trueBeam_, azErr_, elErr_);
    inBeam_ = square(azErr_ / (trueBeam_.beamAz / 2)) + square(elErr_ / (trueBeam_.beamEl / 2)) <= 1;
  }
  void signal(double t) {
    if (haveDrone_ && t >= nextSignal_) {            // the CPE710 gives a new value about five times a second
      nextSignal_ = t + 0.2;
      fade_ = fade_ * std::exp(-0.1) + rng_.gauss(fadeSigma_) * std::sqrt(1 - std::exp(-0.2));
      signal_ = power1m_ - 20 * std::log10(std::max(1.0, range_)) - loss_ + fade_;
      readings_.push_back({t + signalLatency_, std::round(signal_ + rng_.gauss(1.5))});
    }
    while (!readings_.empty() && readings_.front().first <= t) {
      reading_ = readings_.front().second; if (signalWorks_) core_->signal(reading_, t); readings_.pop_front();
    }
  }

  // ---------------------------------------------------------------- sensors, core, motors
  double encoder(double x) {
    const double q = 2 * kPi / 16384;
    return std::round((x + encWave_ * std::sin(x + encPhase_) + rng_.gauss(0.02 * D2R)) / q) * q;
  }
  void control(double t, double dt, gz::sim::EntityComponentManager& ecm) {
    const double tiltEnc = tiltJoint_ + tiltZero_;
    Sensors s;
    s.pan = encoder(pan_); s.tilt = encoder(tiltEnc);
    s.gyro = Vec3{tiltVel_, panVel_ * std::sin(tiltJoint_), panVel_ * std::cos(tiltJoint_)} + gyroBias_ +
             Vec3{rng_.gauss(0.002), rng_.gauss(0.002), rng_.gauss(0.002)};
    s.accel = rotX(rotZ(truth_.up, -pan_), -tiltJoint_) + accBias_ + Vec3{rng_.gauss(0.004), rng_.gauss(0.004), rng_.gauss(0.004)};
    s.panSteps = stepsPan_ * GearedStepper::kStep; s.tiltSteps = stepsTilt_ * GearedStepper::kStep;
    if (k_ % 10 == 0) core_->slow(t);
    const Drive d = core_->fast(s, t, dt);
    if (core_->mode() != mode_) { mode_ = core_->mode(); event(t, "mode", std::string(modeName(mode_)) + ": " + core_->status(t).note); }
    stepsPan_ = std::round(d.pan / GearedStepper::kStep); stepsTilt_ = std::round(d.tilt / GearedStepper::kStep);

    double wp, wt; windTorque(t, wp, wt);
    const double tp = panDrive_.step(stepsPan_ * GearedStepper::kStep, pan_, panVel_, wp, dt);
    const double tt = tiltDrive_.step(stepsTilt_ * GearedStepper::kStep, tiltEnc, tiltVel_, wt, dt);
    joint_[0].SetForce(ecm, {tp + wp}); joint_[1].SetForce(ecm, {tt + wt});
    if (k_ % 10 == 0) {                              // the visible gears follow the motors
      const double g[4] = {panDrive_.rotor * 9.375, -panDrive_.rotor * 4.6875, (tiltDrive_.rotor - tiltZero_) * 9.375, -(tiltDrive_.rotor - tiltZero_) * 4.6875};
      const double v[4] = {panDrive_.rotorVel * 9.375, -panDrive_.rotorVel * 4.6875, tiltDrive_.rotorVel * 9.375, -tiltDrive_.rotorVel * 4.6875};
      for (int i = 0; i < 4; ++i) { joint_[2 + i].ResetPosition(ecm, {g[i]}); joint_[2 + i].ResetVelocity(ecm, {v[i]}); }
    }
  }
  // Same hand estimate as firmware/sim: safety factor 2.7 (pan) and 3.1 (tilt) at 18 m/s.
  void windTorque(double t, double& wp, double& wt) {
    if (k_ % 10 == 0) {
      turb_ = turb_ * std::exp(-0.01 / 1.5) + rng_.gauss(0.15 * wind_) * std::sqrt(1 - std::exp(-0.02 / 1.5));
      swirl_ = swirl_ * std::exp(-0.01 / 0.5) + rng_.gauss(0.35) * std::sqrt(1 - std::exp(-0.02 / 0.5));
      if (t > nextGust_) {
        gustT_ = t; gustLen_ = rng_.range(2, 6); gustA_ = wind_ > 0 ? rng_.range(3, 7) * std::max(1.0, wind_ / 8) : 0;
        nextGust_ = t + gustLen_ + rng_.range(4, 15);
      }
    }
    const double gust = t - gustT_ < gustLen_ ? gustA_ / 2 * (1 - std::cos(2 * kPi * (t - gustT_) / gustLen_)) : 0;
    windNow_ = std::max(0.0, wind_ + turb_ + gust) * windGain_;
    const double rel = pan_ + truth_.north - windDir_, u2 = windNow_ * windNow_;
    wp = 0.0042 * u2 * clampd(std::sin(2 * rel) + swirl_, -1, 1);
    wt = 0.0036 * u2 * clampd(std::sin(2 * tiltJoint_) * std::cos(rel) + swirl_, -1, 1);
  }

  // ---------------------------------------------------------------- records
  void event(double t, const char* what, const std::string& detail) {
    if (events_) { std::fprintf(events_, "%.3f,%s,\"%s\"\n", t, what, detail.c_str()); std::fflush(events_); }
    gzmsg << "[SentrySight] " << t << " s  " << what << "  " << detail << std::endl;
  }
  void record(double t) {
    const Status st = core_->status(t);
    const double err = std::acos(clampd(std::cos(azErr_) * std::cos(elErr_), -1, 1)) * R2D;
    const double northErr = wrapPi(core_->calibration().north + core_->align().north() - truth_.north) * R2D;
    const double tiltErr = (core_->calibration().tiltZero + core_->align().tilt() - tiltZero_ - beamSkew_) * R2D;
    const bool ok = signal_ > minSignal_;
    if (haveDrone_) {
      std::fprintf(csv_, "%.3f,%s,%d,%d,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.2f,%.2f,%.0f,%d,%.3f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%.3f,%.2f,%.3f\n",
                   t, modeName(mode_), airborne_, cut_, dronePos_.x, dronePos_.y, dronePos_.z, range_, losPan_ * R2D, losTilt_ * R2D,
                   pan_ * R2D, tiltJoint_ * R2D, azErr_ * R2D, elErr_ * R2D, err, inBeam_, loss_, signal_, reading_, ok,
                   std::min(t - lastArrival_, 999.0), delayTrue_, delayEst_, northErr, tiltErr, st.panErr * R2D, st.tiltErr * R2D,
                   panDrive_.command * R2D, (tiltDrive_.command - tiltZero_) * R2D, panDrive_.slips, tiltDrive_.slips, st.largeMoves,
                   st.dither * R2D, windNow_, gpsErr_);
      if (k_ % 1000 == 0) std::fflush(csv_);
    } else {
      benchRow(t, st);
    }
    char b[700];
    const int n = std::snprintf(b, sizeof b,
      "{\"t\":%.2f,\"mode\":\"%s\",\"note\":\"%s\",\"airborne\":%s,\"link_cut\":%s,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"range\":%.1f,"
      "\"pan\":%.2f,\"tilt\":%.2f,\"error\":%.2f,\"in_beam\":%s,\"signal\":%.1f,\"telemetry_age\":%.2f,\"delay_ms\":%.0f,\"synced\":%s,\"wind\":%.1f}",
      t, modeName(mode_), st.note, airborne_ ? "true" : "false", cut_ ? "true" : "false", dronePos_.x, dronePos_.y, dronePos_.z, range_,
      pan_ * R2D, tiltJoint_ * R2D, err, inBeam_ ? "true" : "false", signal_, std::min(t - lastArrival_, 999.0), delayEst_ * 1e3,
      st.clockSynced ? "true" : "false", windNow_);
    if (k_ % 100 == 0) console_.send(statusPort_, b, size_t(n));
    gz::msgs::Double m; m.set_data(signal_); pubSignal_.Publish(m); m.set_data(err); pubError_.Publish(m); m.set_data(range_); pubRange_.Publish(m);
    gz::msgs::Boolean bo; bo.set_data(inBeam_); pubInBeam_.Publish(bo);
    gz::msgs::StringMsg s; s.set_data(std::string(b, size_t(n))); pubStatus_.Publish(s);
    gz::msgs::Model js; js.set_name("cpe710_tracker");
    const double now[2][2] = {{pan_, panVel_}, {tiltJoint_, tiltVel_}}; const char* jn[2] = {"pan_joint", "tilt_joint"};
    auto* st0 = js.mutable_header()->mutable_stamp(); st0->set_sec(int64_t(t)); st0->set_nsec(int32_t((t - std::floor(t)) * 1e9));
    for (int i = 0; i < 2; ++i) { auto* j = js.add_joint(); j->set_name(jn[i]); j->mutable_axis1()->set_position(now[i][0]); j->mutable_axis1()->set_velocity(now[i][1]); }
    pubJoints_.Publish(js);
  }
  void benchRow(double t, const Status& st) {        // no drone in the world: only the axes are of interest
    std::fprintf(csv_, "%.3f,%s,0,0,0,0,0,0,0,0,%.3f,%.3f,0,0,0,0,0,0,0,0,999,0,0,0,0,%.3f,%.3f,%.3f,%.3f,%d,%d,0,0,%.2f,0\n", t, modeName(mode_),
                 pan_ * R2D, tiltJoint_ * R2D, st.panErr * R2D, st.tiltErr * R2D, panDrive_.command * R2D, (tiltDrive_.command - tiltZero_) * R2D,
                 panDrive_.slips, tiltDrive_.slips, windNow_);
    if (k_ % 1000 == 0) std::fflush(csv_);
  }

  gz::sim::Model model_; gz::sim::Joint joint_[6]; gz::sim::Entity mast_{0}, tilt_{0}, drone_{gz::sim::kNullEntity};
  std::string droneName_; bool ready_ = false, warned_ = false, started_ = false, autostart_ = true, stored_ = false, haveDrone_ = false;
  long k_ = 0; Rng rng_; Config cfg_, trueBeam_; std::unique_ptr<Tracker> core_; Mode mode_ = Mode::IDLE;
  // installation
  double tiltZero_ = 0, beamSkew_ = 0, startPan_ = 0, startTilt_ = 0, encWave_ = 0, encPhase_ = 0, storedNorthErr_ = 0, storedTiltErr_ = 0;
  Vec3 accBias_, gyroBias_, axis_; Mount truth_; Geodetic axisGeo_, base_; LocalFrame axisFrame_;
  // axes
  GearedStepper panDrive_{0.318, 400}, tiltDrive_{0.0229, 300};
  double pan_ = 0, tiltJoint_ = 0, panVel_ = 0, tiltVel_ = 0, stepsPan_ = 0, stepsTilt_ = 0;
  // drone
  Vec3 dronePos_, gpsWander_; double groundZ_ = 1e9, tFly_ = -1, range_ = 0, azErr_ = 0, elErr_ = 0, losPan_ = 0, losTilt_ = 0, gpsErr_ = 0; bool airborne_ = false;
  // links
  UdpPort link_, console_; int px4Port_ = 0, statusPort_ = 0; MavParser fromPx4_; bool rtk_ = true;
  std::deque<Packet> up_, down_; std::vector<std::vector<uint8_t>> fromCore_;
  double delayDown_ = 0, delayUp_ = 0, jitter_ = 0, lastUp_ = 0, lastDown_ = 0, next1005_ = 10, lastArrival_ = -1e9, delayTrue_ = 0, delayEst_ = 0;
  double cutAt_ = -1, cutFor_ = 0; bool cut_ = false, cutAbsolute_ = false;
  // signal
  std::deque<std::pair<double, double>> readings_;
  double power1m_ = 0, fadeSigma_ = 0, minSignal_ = 0, signalLatency_ = 0.3, fade_ = 0, loss_ = 0, signal_ = -120, reading_ = -120, nextSignal_ = 0;
  bool signalWorks_ = true, inBeam_ = false;
  // wind
  double wind_ = 0, windDir_ = 0, windGain_ = 1, turb_ = 0, swirl_ = 0, gustT_ = -1e9, gustLen_ = 1, gustA_ = 0, nextGust_ = 5, windNow_ = 0;
  // records
  FILE *csv_ = nullptr, *events_ = nullptr; gz::transport::Node node_; std::mutex mutex_; std::vector<std::string> queue_;
  gz::transport::Node::Publisher pubSignal_, pubError_, pubRange_, pubInBeam_, pubStatus_, pubJoints_;
};
}  // namespace sentrysight

GZ_ADD_PLUGIN(sentrysight::TrackerSystem, gz::sim::System, sentrysight::TrackerSystem::ISystemConfigure, sentrysight::TrackerSystem::ISystemPreUpdate)
