#include "tc_tracker.h"
namespace tc {

const char* modeName(Mode m) {
  static const char* n[] = {"IDLE", "WAIT_BASE", "LEVEL", "WAIT_PAD", "SCAN", "TRACK", "SIGNAL_ONLY", "HOLD", "MANUAL", "FAULT"};
  return n[int(m)];
}

Tracker::Tracker(const Config& c, SendFn up, void* ctx)
    : cfg_(c), send_(up), ctx_(ctx), est_(cfg_), align_(cfg_), pilot_(cfg_), plan_(cfg_),
      panLoop_(cfg_, cfg_.pan), tiltLoop_(cfg_, cfg_.tilt) {
  mount_.antenna = cfg_.gnssAntenna;
  for (int i = 0; i < kHist; ++i) hT_[i] = -1e9, hP_[i] = hE_[i] = 0;
}

void Tracker::applyCal() { mount_.up = cal_.up; mount_.tiltZero = cal_.tiltZero; mount_.north = cal_.north; }
Mount Tracker::trimmed() const {
  Mount m = mount_; m.north += align_.north(); m.tiltZero += align_.tilt(); return m;
}
void Tracker::enter(Mode m, double now, const char* note) { mode_ = m; tMode_ = now; note_ = note; phase_ = 0; }

Sensors Tracker::snapshot() const {       // fast() may interrupt the copy, so check and repeat
  Sensors s; uint32_t a;
  do { a = seq_; s = sens_; } while (a != seq_);
  return s;
}

// ---------------------------------------------------------------- 1 kHz loop
Drive Tracker::fast(const Sensors& s, double now, double dt) {
  seq_ = seq_ + 1; sens_ = s; seq_ = seq_ + 1;
  const Refs& r = refs_[live_];
  Drive d; d.enable = r.enable;
  if (!r.enable) { running_ = false; d.pan = s.panSteps; d.tilt = s.tiltSteps; return d; }
  if (!running_) { panLoop_.start(s.pan, s.panSteps); tiltLoop_.start(s.tilt, s.tiltSteps); running_ = true; }
  const double h = clampd(now - r.t, 0, 0.05);     // a late plan is not followed blindly for long
  AxisRef p = r.pan, t = r.tilt;
  p.pos += p.vel * h + 0.5 * p.acc * h * h; p.vel += p.acc * h;
  t.pos += t.vel * h + 0.5 * t.acc * h * h; t.vel += t.acc * h;
  p.pos = clampd(p.pos, cfg_.pan.posMin, cfg_.pan.posMax);
  t.pos = clampd(t.pos, cfg_.tilt.posMin, cfg_.tilt.posMax);
  // Panel rates about the two axes, from a gyro that tilts with the panel.
  const double el = s.tilt - mount_.tiltZero;
  const double wPan = s.gyro.z * std::cos(el) + s.gyro.y * std::sin(el);
  d.pan = panLoop_.step(p, s.pan, wPan, s.panSteps, dt);
  d.tilt = tiltLoop_.step(t, s.tilt, s.gyro.x, s.tiltSteps, dt);
  return d;
}

void Tracker::publish(double now, bool enable, double dAz, double dEl, double cosEl, double w) {
  const int next = 1 - live_;
  Refs& r = refs_[next];
  r.pan = plan_.pan(); r.tilt = plan_.tilt(); r.t = now; r.enable = enable;
  if (dAz != 0 || dEl != 0) {
    const double k = 1 / (cosEl > 0.35 ? cosEl : 0.35);
    // dAz, dEl are the two halves of a circle: a cos, a sin. Their rates follow directly.
    r.pan.pos += dAz * k; r.pan.vel += -w * dEl * k; r.pan.acc += -w * w * dAz * k;
    r.tilt.pos += dEl; r.tilt.vel += w * dAz; r.tilt.acc += -w * w * dEl;
  }
  live_ = next;
}

bool Tracker::encoderAt(double t, double& p, double& e) const {
  int b = -1; double bd = 0.03;
  for (int i = 0; i < kHist; ++i) { const double d = std::fabs(hT_[i] - t); if (d < bd) { bd = d; b = i; } }
  if (b < 0) return false;
  p = hP_[b]; e = hE_[b]; return true;
}

// ---------------------------------------------------------------- inputs
void Tracker::gnssByte(uint8_t c, double now) {
  if (gnss_.feed(c) == GnssBase::RTCM)
    out_.rtcm(gnss_.rtcm(), gnss_.rtcmLen(), [&](const uint8_t* f, size_t n) { send_(ctx_, f, n); });
  if (gnss_.haveBase() && (gnss_.baseEcef() - baseSet_).norm() > 0.005) {
    baseSet_ = gnss_.baseEcef(); frame_.setEcef(baseSet_); est_.reset();
  }
  (void)now;
}
void Tracker::telemetryByte(uint8_t c, double now) { if (mav_.feed(c)) onMav(now); }

void Tracker::onMav(double now) {
  const MavMessage& m = mav_.message();
  if (m.compid != 1) return;                       // 1 = the autopilot itself
  if (!droneSys_) droneSys_ = m.sysid;
  if (m.sysid != droneSys_) return;
  switch (m.id) {
    case MSG_TIMESYNC: {
      const int64_t tc1 = m.get<int64_t>(0), ts1 = m.get<int64_t>(8);
      uint8_t b[40];
      if (tc1 == 0) { send_(ctx_, b, out_.timesync(b, int64_t(now * 1e9), ts1)); }
      else if (ts1 == askStamp_ && useTimesync) clock_.onReply(double(ts1) * 1e-9, now, double(tc1) * 1e-9);
      break;
    }
    case MSG_GPS_RAW_INT: {
      fixType_ = m.get<uint8_t>(28);
      const int32_t ell = m.get<int32_t>(30);
      if (ell != 0 && fixType_ >= 3) { undulation_ = (ell - m.get<int32_t>(16)) * 1e-3; haveUnd_ = true; }
      break;
    }
    case MSG_GLOBAL_POSITION_INT: {
      const double remote = m.get<uint32_t>(0) * 1e-3;
      clock_.onStamp(now, remote);
      if (!frame_.valid() || fixType_ < 3) break;
      const double t = clock_.toLocal(remote, cfg_.assumedDelay);
      Geodetic g{m.get<int32_t>(4) * 1e-7 * D2R, m.get<int32_t>(8) * 1e-7 * D2R, m.get<int32_t>(12) * 1e-3 + undulation_};
      const Vec3 v{m.get<int16_t>(22) * 0.01, m.get<int16_t>(20) * 0.01, -m.get<int16_t>(24) * 0.01};
      est_.update(t, frame_.toEnu(g), v, fixType_);
      lastTelem_ = now; lastDelay_ = now - t;
      break;
    }
  }
}

void Tracker::signal(double dBm, double now, double age) {
  rssi_ = dBm; lastRssi_ = now; rssiTaken_ = now - (age < 0 ? cfg_.rssiLatency : age); rssiNew_ = true;
}

void Tracker::link(double now) {
  uint8_t b[64];
  if (now - tBeat_ >= 1.0) { tBeat_ = now; send_(ctx_, b, out_.heartbeat(b)); }
  if (!droneSys_) return;
  if (useTimesync && now - tSync_ >= (syncCount_ < 12 ? 0.25 : 1.0)) {
    tSync_ = now; ++syncCount_; askStamp_ = int64_t(now * 1e9);
    send_(ctx_, b, out_.timesync(b, 0, askStamp_));
  }
  if (now - tAsk_ >= 5.0 && (now - lastTelem_ > 1.0 || tAsk_ < 0)) {     // ask for the streams we need
    tAsk_ = now;
    send_(ctx_, b, out_.requestInterval(b, droneSys_, MSG_GLOBAL_POSITION_INT, 10));
    send_(ctx_, b, out_.requestInterval(b, droneSys_, MSG_GPS_RAW_INT, 2));
  }
  const bool s = clock_.synced(now);
  if (s != wasSynced_) { align_.setDelaySigma(s ? cfg_.delaySigmaSynced : cfg_.delaySigmaUnsynced); wasSynced_ = s; }
}

// ---------------------------------------------------------------- commands
void Tracker::begin(double now, bool stored) {
  const Sensors s = snapshot();
  plan_.reset(s.pan, s.tilt); retries_ = 0; autoRetries_ = 0; configured_ = false; est_.reset();
  align_.reset(1 * D2R, 0.5 * D2R, wasSynced_ ? cfg_.delaySigmaSynced : cfg_.delaySigmaUnsynced);
  if (stored && cal_.level && cal_.heading) { configured_ = true; enter(Mode::WAIT_BASE, now, "using stored calibration"); }
  else { cal_ = Calibration(); applyCal(); enter(Mode::LEVEL, now, "finding level"); level_.clear(); pose_ = 0; tPose_ = now; accN_ = 0; accSum_ = {}; }
}
void Tracker::stop(const char* why) { autoRetries_ = 3; mode_ = Mode::IDLE; note_ = why; refs_[1 - live_].enable = false; live_ = 1 - live_; }
void Tracker::fault(const char* why) {
  if (mode_ == Mode::FAULT) return;
  const int n = autoRetries_; stop(why); autoRetries_ = n; mode_ = Mode::FAULT; tMode_ = lastSlow_;
}
void Tracker::goTo(double p, double t) {
  const Sensors s = snapshot();
  if (mode_ == Mode::FAULT) return;
  if (mode_ == Mode::IDLE) plan_.reset(s.pan, s.tilt);
  manPan_ = p; manTilt_ = t; mode_ = Mode::MANUAL; note_ = "manual";
}
void Tracker::setNorth(double pan, double bearing) {
  cal_.north = wrapPi(-bearing - pan); cal_.heading = true; applyCal(); calDirty_ = true;
  align_.reset(2 * D2R, 0.5 * D2R, wasSynced_ ? cfg_.delaySigmaSynced : cfg_.delaySigmaUnsynced);
}

// ---------------------------------------------------------------- 100 Hz loop
void Tracker::slow(double now) {
  link(now);
  const double dt = lastSlow_ < 0 ? 0.01 : clampd(now - lastSlow_, 0.001, 0.05);
  lastSlow_ = now;
  const Sensors s = snapshot();
  hT_[hAt_] = now; hP_[hAt_] = s.pan; hE_[hAt_] = s.tilt; hAt_ = (hAt_ + 1) % kHist;
  // An axis far from its plan for more than 1.5 s is blocked, unpowered or wired the wrong way round.
  const bool lost = running_ && refs_[live_].enable && std::fmax(std::fabs(panLoop_.error()), std::fabs(tiltLoop_.error())) > 15 * D2R;
  farOff_ = lost ? farOff_ + dt : 0;
  if (farOff_ > 1.5) { farOff_ = 0; fault("axis blocked or motor not following"); return; }
  if (mode_ == Mode::FAULT && configured_ && autoRetries_ < 3 && now - tMode_ > 5) {   // in flight, try again
    ++autoRetries_; plan_.reset(s.pan, s.tilt); enter(Mode::HOLD, now, "restarted after a fault");
  }
  switch (mode_) {
    case Mode::IDLE: case Mode::FAULT: break;
    case Mode::LEVEL: runLevel(now, dt); break;
    case Mode::WAIT_BASE:
      plan_.moveTo(plan_.pan().pos, plan_.tilt().pos, 30 * D2R, dt); publish(now, true);
      if (gnss_.haveBase()) {
        if (configured_) enter(Mode::HOLD, now, "waiting for the drone");
        else enter(Mode::WAIT_PAD, now, "waiting for the drone to stand on the pad");
        padN_ = 0; padSum_ = {}; tStill_ = now;
      }
      break;
    case Mode::WAIT_PAD: runWaitPad(now, dt); break;
    case Mode::SCAN: runScan(now, dt); break;
    case Mode::MANUAL: plan_.moveTo(manPan_, manTilt_, 60 * D2R, dt); publish(now, true); break;
    case Mode::TRACK: case Mode::SIGNAL_ONLY: case Mode::HOLD: runTrack(now, dt); break;
  }
  rssiNew_ = false;
}

void Tracker::runLevel(double now, double dt) {
  // 8 pan angles with the panel upright, then the same 8 with it upside down.
  // Only the upside-down half separates the tilt zero from the accelerometer's own bias.
  const int i = pose_ < 8 ? pose_ : 15 - pose_;
  plan_.moveTo((-157.5 + 45 * i) * D2R, (pose_ < 8 ? 20 : 160) * D2R, 60 * D2R, dt);
  publish(now, true);
  const bool there = std::fabs(plan_.pan().vel) + std::fabs(plan_.tilt().vel) < 1e-3;
  if (!there) { tPose_ = now; accN_ = 0; accSum_ = {}; return; }
  if (now - tPose_ < 1.0) return;
  const Sensors s = snapshot();
  accSum_ = accSum_ + s.accel; ++accN_;
  if (now - tPose_ < 2.0) return;
  level_.add(s.pan, s.tilt, accSum_ * (1.0 / accN_));
  tPose_ = now; accN_ = 0; accSum_ = {};
  if (++pose_ < 16) return;
  double rms = 0;
  if (!level_.solve(cal_.up, cal_.tiltZero, rms) || rms > 0.02) { fault("level fit failed: check the gyro board"); return; }
  if (std::acos(cal_.up.z) > 8 * D2R) { fault("mast leans more than 8 degrees"); return; }
  cal_.level = true; applyCal();
  enter(Mode::WAIT_BASE, now, "waiting for the base survey");
}

void Tracker::runWaitPad(double now, double dt) {
  plan_.moveTo(plan_.pan().pos, plan_.tilt().pos, 30 * D2R, dt); publish(now, true);
  if (!est_.valid() || now - lastTelem_ > cfg_.telemetryTimeout) { padN_ = 0; tStill_ = now; note_ = "waiting for telemetry"; return; }
  if (fixType_ < cfg_.minFixForCalibration) { padN_ = 0; tStill_ = now; note_ = "waiting for an RTK fix"; return; }
  if (est_.lastFix() == lastPadFix_) return;
  lastPadFix_ = est_.lastFix();
  const Vec3 p = est_.posAt(lastPadFix_);
  if (padN_ == 0) { padRef_ = p; padSum_ = {}; tStill_ = now; }
  if ((p - padRef_).norm() > 0.15) { padN_ = 0; note_ = "waiting for the drone to stand still"; return; }
  padSum_ = padSum_ + p; ++padN_; note_ = "averaging the pad position";
  if (now - tStill_ < cfg_.padStillTime) return;
  if (now - lastRssi_ > cfg_.rssiTimeout) { note_ = "no signal strength: cannot find north"; return; }
  pad_ = padSum_ * (1.0 / padN_);
  enter(Mode::SCAN, now, "sweeping for north"); sweep_.clear();
}

void Tracker::runScan(double now, double dt) {
  // Tilt that would hit the pad if the pad were at this pan angle.
  auto padDir = [&](double pan) { Mount m = mount_; m.north = northFromPan(m, pad_, pan); return m.toMast(pad_).unit(); };
  const double full = 2 * kPi / cfg_.coarseTime, slowRate = 2 * cfg_.fineSpan / cfg_.fineTime;
  double pan = plan_.pan().pos, rate = 60 * D2R; bool take = false;
  const bool close = std::fabs(plan_.pan().vel) < 1e-3;
  if (phase_ == 0) { pan = -kPi; if (close && std::fabs(plan_.pan().pos + kPi) < 1e-3) phase_ = 1; }
  if (phase_ == 1) {
    pan = kPi + 5 * D2R; rate = full; take = true;
    if (plan_.pan().pos > kPi + 4.9 * D2R) {
      double h = 0;
      if (!sweep_.coarsePeak(scanMid_, h)) {
        if (++retries_ > 2) { enter(Mode::HOLD, now, "north not found: check the radio link, then restart"); return; }
        phase_ = 0; sweep_.clear(); return;
      }
      sweep_.clear(); phase_ = 2;
    }
  }
  if (phase_ == 2) { pan = scanMid_ - cfg_.fineSpan; if (close && std::fabs(plan_.pan().pos - pan) < 1e-3) phase_ = 3; }
  // Both ways, so that a delay in the signal reading shifts the two halves oppositely and cancels.
  if (phase_ == 3) { pan = scanMid_ + cfg_.fineSpan; rate = slowRate; take = true; if (std::fabs(plan_.pan().pos - pan) < 1e-3) phase_ = 4; }
  else if (phase_ == 4) {
    pan = scanMid_ - cfg_.fineSpan; rate = slowRate; take = true;
    if (std::fabs(plan_.pan().pos - pan) < 1e-3) {
      const Vec3 d = padDir(scanMid_);
      double peak, sig;
      if (!sweep_.finePeak(cfg_, std::hypot(d.x, d.y), peak, sig) || sig > 1.0 * D2R) {
        if (++retries_ > 2) { enter(Mode::HOLD, now, "north sweep too noisy: restart"); return; }
        phase_ = 0; sweep_.clear(); return;
      }
      scanPos_ = peak; phase_ = 5;
      cal_.north = northFromPan(mount_, pad_, peak); cal_.heading = true; calDirty_ = true; applyCal();
      align_.reset(std::fmax(sig * 1.5, 0.15 * D2R), 0.3 * D2R, wasSynced_ ? cfg_.delaySigmaSynced : cfg_.delaySigmaUnsynced);
    }
  } else if (phase_ == 5) {                       // look back at the drone before saying "ready"
    pan = scanPos_;
    if (std::fabs(plan_.pan().pos - pan) < 1e-3) { configured_ = true; enter(Mode::TRACK, now, "ready for take-off"); return; }
  }
  const double el = clampd(bestTilt(padDir(plan_.pan().pos), plan_.pan().pos) + mount_.tiltZero, cfg_.tilt.posMin, cfg_.tilt.posMax);
  plan_.moveTo(pan, el, rate, dt); publish(now, true);
  double p, t;
  if (take && rssiNew_ && encoderAt(rssiTaken_, p, t)) sweep_.add(p, rssi_);
}

void Tracker::runTrack(double now, double dt) {
  const bool gps = est_.valid() && now - lastTelem_ < cfg_.telemetryTimeout;
  const bool sig = now - lastRssi_ < cfg_.rssiTimeout;
  if (!configured_ || (!est_.valid() && mode_ != Mode::SIGNAL_ONLY)) {
    plan_.moveTo(plan_.pan().pos, plan_.tilt().pos, 30 * D2R, dt); publish(now, true); return;
  }
  const Mount m = trimmed();
  const double lead = align_.delay() + cfg_.motorDelay;
  double p, t;
  if (gps) {
    if (mode_ != Mode::TRACK) enter(Mode::TRACK, now, "tracking");
    const double r = est_.posAt(now).norm();
    // Plain GPS at close range is worse than the beam model, so it must not teach the filter.
    if (rssiNew_ && r > 4 && est_.posSigma() < 0.02 * r && encoderAt(rssiTaken_, p, t))
      align_.update(rssi_, rssiTaken_, p, t, est_, mount_);
  } else if (mode_ == Mode::TRACK) {
    if (sig && align_.haveSignalModel()) {
      const Vec3 a = m.toMast(est_.posAt(now + lead)), b = m.toMast(est_.posAt(now + lead + 0.1));
      pilot_.start(now, a, (b.unit() - a.unit()) * 10, 1.0 * D2R, align_.refPower() - 20 * std::log10(std::fmax(a.norm(), 1)));
      enter(Mode::SIGNAL_ONLY, now, "telemetry lost: steering on signal strength");
    } else enter(Mode::HOLD, now, "telemetry and signal lost");
  } else if (mode_ == Mode::SIGNAL_ONLY) {
    if (rssiNew_ && encoderAt(rssiTaken_, p, t)) pilot_.update(rssi_, rssiTaken_, p, t, m);
    if (!sig || now - tMode_ > cfg_.giveUp) enter(Mode::HOLD, now, "link lost: holding the last direction");
  }

  if (mode_ == Mode::HOLD) {
    plan_.moveTo(plan_.pan().pos, plan_.tilt().pos, 30 * D2R, dt); publish(now, true); dither_ = 0; return;
  }
  Vec3 dirs[Planner::kN + 1], soon; const double ahead = 0.02;
  if (mode_ == Mode::TRACK) {
    for (int j = 0; j <= Planner::kN; ++j) dirs[j] = m.toMast(est_.posAt(now + lead + j * Planner::kDt)).unit();
    soon = m.toMast(est_.posAt(now + lead + ahead)).unit();
  } else {
    for (int j = 0; j <= Planner::kN; ++j) dirs[j] = pilot_.dirAt(now + (j < 5 ? j : 5) * Planner::kDt);
    soon = pilot_.dirAt(now + ahead);
  }
  plan_.step(dirs, soon, ahead, m.tiltZero, dt);

  // A small circle around the drone lets signal strength show which way the error lies.
  // It shrinks as the trims become certain and stops when nothing can be learned from it.
  const double unsure = std::fmax(align_.sigma(0), align_.sigma(1));
  double want = 0;
  if (sig) want = mode_ == Mode::SIGNAL_ONLY ? 1.5 * D2R : clampd(3 * unsure, cfg_.ditherMin, cfg_.ditherMax);
  dither_ += clampd(want - dither_, -0.5 * D2R * dt, 0.5 * D2R * dt);
  const double w = 2 * kPi / cfg_.ditherPeriod;
  phaseD_ = std::fmod(phaseD_ + w * dt, 2 * kPi);
  publish(now, true, dither_ * std::cos(phaseD_), dither_ * std::sin(phaseD_), std::hypot(dirs[0].x, dirs[0].y), w);
}

Status Tracker::status(double now) const {
  Status s{}; const Sensors k = snapshot();
  s.mode = mode_; s.note = note_; s.pan = k.pan; s.tilt = k.tilt;
  s.panErr = panLoop_.error(); s.tiltErr = tiltLoop_.error();
  if (est_.valid()) {
    const Vec3 p = est_.posAt(est_.lastFix()); s.range = p.norm();
    s.elevation = std::atan2(p.z, std::hypot(p.x, p.y)); s.bearing = std::atan2(p.x, p.y);
  }
  s.fixType = fixType_; s.telemetryAge = now - lastTelem_; s.delay = lastDelay_; s.roundTrip = clock_.roundTrip();
  s.clockSynced = clock_.synced(now); s.rssi = rssi_; s.rssiAge = now - lastRssi_;
  s.trimNorth = align_.north(); s.trimTilt = align_.tilt(); s.trimDelay = align_.delay();
  s.trimSigma = std::fmax(align_.sigma(0), align_.sigma(1)); s.dither = dither_;
  s.skipsPan = panLoop_.skips(); s.skipsTilt = tiltLoop_.skips(); s.largeMoves = plan_.largeMoves;
  return s;
}
}  // namespace tc
