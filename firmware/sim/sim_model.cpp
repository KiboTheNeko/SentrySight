#include "sim_model.h"
#include <algorithm>
namespace sim {

static void put(uint8_t* p, size_t at, const void* v, size_t n) { std::memcpy(p + at, v, n); }

// RTCM 1005 with an antenna position, as the LG290P sends once its survey is done.
static std::vector<uint8_t> make1005(const Vec3& e) {
  std::vector<uint8_t> f(3 + 19 + 3, 0);
  int at = 24;
  auto bits = [&](uint64_t v, int n) { for (int i = n - 1; i >= 0; --i, ++at) f[at >> 3] |= uint8_t(((v >> i) & 1) << (7 - (at & 7))); };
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

static Geodetic enuToGeo(const Geodetic& o, const Vec3& p) {
  const double sl = std::sin(o.lat), cl = std::cos(o.lat), so = std::sin(o.lon), co = std::cos(o.lon);
  const Vec3 d{-so * p.x - sl * co * p.y + cl * co * p.z, co * p.x - sl * so * p.y + cl * so * p.z, cl * p.y + sl * p.z};
  return fromEcef(toEcef(o) + d);
}

struct Packet { double at; std::vector<uint8_t> data; double captured = -1; };
struct Uplink { std::vector<std::vector<uint8_t>> sent; };
static void onUplink(void* ctx, const uint8_t* d, size_t n) { static_cast<Uplink*>(ctx)->sent.emplace_back(d, d + n); }

struct Leg { Vec3 to; double speed, hold; const char* name; };

Result fly(const Scenario& sc) {
  Rng rng(sc.seed);
  Config cfg; cfg.assumedDelay = sc.assumedDelay;
  Uplink up;
  auto tr = std::make_unique<Tracker>(cfg, onUplink, &up);
  tr->useTimesync = sc.timesync;

  // The installation, unknown to the tracker
  Mount truth;
  const double leanA = rng.range(-kPi, kPi), lean = rng.range(0, 2) * D2R;
  truth.up = {std::sin(lean) * std::cos(leanA), std::sin(lean) * std::sin(leanA), std::cos(lean)};
  truth.north = rng.range(-kPi, kPi); truth.tiltZero = rng.range(-3, 3) * D2R; truth.antenna = cfg.gnssAntenna;
  const double beamSkew = sc.storedTiltError + rng.gauss(0.2) * D2R;        // radio beam against the panel, up or down
  const Vec3 accBias{rng.gauss(0.01), rng.gauss(0.01), rng.gauss(0.01)}, gyroBias{rng.gauss(0.005), rng.gauss(0.005), rng.gauss(0.005)};
  const double incl = rng.range(0.01, 0.05) * D2R, inclPh = rng.range(0, 6);

  Axis pan(0.318, 400), tilt(0.0229, 300);
  pan.reset(rng.range(-170, 170) * D2R); tilt.reset(rng.range(-5, 40) * D2R);

  // The flight
  const double H = sc.roof ? 9.0 : 0.0, axis = 1.84 + H;                     // ground is z = -axis
  const double padB = rng.range(-kPi, kPi), padD = rng.range(sc.roof ? 8 : 6, 30);
  const Vec3 pad{padD * std::cos(padB), padD * std::sin(padB), -axis};
  Vec3 p = pad, v, a;
  std::vector<Leg> legs{{pad, 1, 5, "pad"}, {pad + Vec3{0, 0, axis + 10}, 3, 4, "climb"},
                        {{rng.range(-2, 2), rng.range(-2, 2), 25}, 8, 8, "hover overhead"}};
  for (int i = 0; i < 4; ++i) {
    const double b = rng.range(-kPi, kPi), d = rng.range(30, 150);
    legs.push_back({{d * std::cos(b), d * std::sin(b), rng.range(10, 60)}, rng.range(8, 15), 1, "leg"});
  }
  const double pb = rng.range(-kPi, kPi), off = rng.range(-6, 6), ph = rng.range(20, 40);
  legs.push_back({{70 * std::cos(pb) - off * std::sin(pb), 70 * std::sin(pb) + off * std::cos(pb), ph}, 12, 1, "leg"});
  legs.push_back({{-70 * std::cos(pb) - off * std::sin(pb), -70 * std::sin(pb) + off * std::cos(pb), ph}, 12, 1, "overhead pass"});
  legs.push_back({pad + Vec3{0, 0, axis + 8}, 15, 3, "return"});
  legs.push_back({pad, 1.5, 6, "landing"});
  size_t leg = 0; double hold = 0; bool flying = false;

  // Links
  std::deque<Packet> down, upl; double nextPos = 0, nextRaw = 0, nextBeat = 0, next1005 = 10;
  const double boot = rng.range(20, 400), drift = rng.gauss(20e-6);            // drone clock
  auto droneClock = [&](double t) { return (t + boot) * (1 + drift); };
  MavWriter drone; drone.sysid = 1; drone.compid = 1; MavParser droneRx;
  const Geodetic site{23.7806 * D2R, 90.4070 * D2R, -40.0};
  const double undul = -54.0;
  Vec3 gnssSlow; double lastDown = 0, lastUp = 0;
  auto sendDown = [&](double t, const uint8_t* d, size_t n, double captured = -1) {
    double at = t + sc.delayDown + (-std::log(1 - rng.range(0, 0.999)) * sc.jitter);
    at = std::max(at, lastDown + double(n) * 10 / 115200); lastDown = at; down.push_back({at, {d, d + n}, captured});
  };
  // Signal
  std::deque<std::pair<double, double>> sig; double fade = 0, nextSig = 0; const double sigLat = rng.range(0.2, 0.4);
  // Wind
  const double windDir = rng.range(-kPi, kPi); double turb = 0, gustT = -1, gustA = 0, gustLen = 1, nextGust = 5, swirl = 0;

  Result res; std::vector<double> errs; long inN = 0, n = 0, landN = 0, landIn = 0, lossN = 0, lossIn = 0; double lossSum = 0;
  double delErr = 0, lastDelErr = 0; long delN = 0;
  FILE* csv = sc.csv ? std::fopen(sc.csv, "w") : nullptr;
  if (csv) std::fprintf(csv, "t,leg,mode,x,y,z,pan,tilt,az_err_deg,el_err_deg,rssi,trim_north_err,trim_delay,pan_loop_err_deg,tilt_loop_err_deg\n");

  const double dt = 1e-3; const int sub = 20; double stepsP = std::round(pan.pos / (0.012 * D2R)), stepsT = std::round(tilt.pos / (0.012 * D2R));
  const double stepA = 0.012 * D2R;
  double tFly = 0; bool started = false, done = false;
  auto noisyEnc = [&](double x) {
    const double q = 2 * kPi / 16384;
    return std::round((x + incl * std::sin(x + inclPh) + rng.gauss(0.02 * D2R)) / q) * q;
  };
  Sensors s; Mode prev = Mode::IDLE;

  for (long k = 0; !done; ++k) {
    const double t = k * dt;
    if (t > 900) break;
    if (!started && t > 0.5) {
      if (sc.stored) {
        Calibration c; c.up = truth.up; c.tiltZero = truth.tiltZero; c.north = truth.north + sc.storedNorthError; c.level = c.heading = true;
        tr->loadCalibration(c);
      }
      tr->begin(t, sc.stored); started = true;
    }
    // ---- drone motion
    if (!flying && tr->mode() == Mode::TRACK) { flying = true; tFly = t; res.tReady = t; res.scanErr = std::fabs(wrapPi(tr->calibration().north - truth.north)) * R2D; }
    if (flying && leg < legs.size()) {
      const Vec3 e = legs[leg].to - p; const double d = e.norm();
      const double sp = std::min(legs[leg].speed, std::sqrt(2 * 2.5 * d));
      const Vec3 vd = d > 0.02 ? e * (sp / d) : Vec3{};
      Vec3 ad = (vd - v) * 2.5; const double am = ad.norm(); if (am > 6) ad = ad * (6 / am);
      if (leg > 0 && p.z > -axis + 0.5) ad = ad + Vec3{rng.gauss(4), rng.gauss(4), rng.gauss(2)};   // gust shake
      a = a + (ad - a) * (dt / 0.15); v = v + a * dt; p = p + v * dt;
      if (p.z < -axis) { p.z = -axis; v.z = std::max(0.0, v.z); }
      if (d < 1.0) { hold += dt; if (hold > legs[leg].hold) { hold = 0; ++leg; } }
      if (leg == legs.size()) done = true;
    }
    if (!flying && t > 400) done = true;

    // ---- radio links
    if (k % 100 == 0) { const double sg = sc.rtk ? 0.01 : 0.8; const double tau = sc.rtk ? 20 : 120; const double f = std::exp(-0.1 / tau);
      gnssSlow = gnssSlow * f + Vec3{rng.gauss(sg), rng.gauss(sg), rng.gauss(sg)} * std::sqrt(1 - f * f); }
    const bool cut = flying && sc.lossAt >= 0 && t - tFly >= sc.lossAt && t - tFly < sc.lossAt + sc.lossFor;
    if (!cut) {
      uint8_t b[300], q[60] = {};
      const uint32_t ms = uint32_t(droneClock(t) * 1e3);
      const Vec3 ant = p + Vec3{rng.gauss(0.01), rng.gauss(0.01), rng.gauss(0.015)} + gnssSlow;
      if (t >= nextPos) {
        nextPos = t + 0.1;
        // position relative to the GNSS antenna of the tracker, which sits at 'site'
        const Vec3 rel = ant - rotZ(rotUpTo(truth.antenna, {-truth.up.x, -truth.up.y, truth.up.z}), truth.north);
        const Geodetic g = enuToGeo(site, rel);
        const int32_t la = int32_t(std::llround(g.lat * R2D * 1e7)), lo = int32_t(std::llround(g.lon * R2D * 1e7)), al = int32_t(std::llround((g.h - undul) * 1e3));
        const int16_t vx = int16_t(std::lround((v.y + rng.gauss(0.05)) * 100)), vy = int16_t(std::lround((v.x + rng.gauss(0.05)) * 100)), vz = int16_t(std::lround(-(v.z + rng.gauss(0.05)) * 100));
        put(q, 0, &ms, 4); put(q, 4, &la, 4); put(q, 8, &lo, 4); put(q, 12, &al, 4); put(q, 20, &vx, 2); put(q, 22, &vy, 2); put(q, 24, &vz, 2);
        sendDown(t, b, drone.frame(b, MSG_GLOBAL_POSITION_INT, q, 28, 104), t);
      }
      if (t >= nextRaw) {
        nextRaw = t + 0.5; std::memset(q, 0, sizeof q);
        const int32_t al = 14000, ell = al + int32_t(undul * 1000); q[28] = sc.rtk ? 6 : 3; q[29] = 20; put(q, 16, &al, 4); put(q, 30, &ell, 4);
        sendDown(t, b, drone.frame(b, MSG_GPS_RAW_INT, q, 52, 24));
      }
      if (t >= nextBeat) { nextBeat = t + 1; std::memset(q, 0, sizeof q); q[4] = 2; q[5] = 3; q[8] = 3; sendDown(t, b, drone.frame(b, MSG_HEARTBEAT, q, 9, 50)); }
    }
    for (auto& f : up.sent) { const double at = std::max(t + sc.delayUp - std::log(1 - rng.range(0, 0.999)) * sc.jitter, lastUp); lastUp = at; upl.push_back({at, std::move(f)}); }
    up.sent.clear();
    while (!upl.empty() && upl.front().at <= t) {
      for (uint8_t c : upl.front().data) if (droneRx.feed(c) && droneRx.message().id == MSG_TIMESYNC && !cut) {
        const auto& m = droneRx.message();
        if (m.get<int64_t>(0) == 0) { uint8_t b[60]; sendDown(t, b, drone.timesync(b, int64_t(droneClock(t) * 1e9), m.get<int64_t>(8))); }
      }
      upl.pop_front();
    }
    while (!down.empty() && down.front().at <= t) { for (uint8_t c : down.front().data) tr->telemetryByte(c, t);
      if (flying && down.front().captured >= 0) {
        lastDelErr = tr->status(t).delay + tr->align().delay() - (t - down.front().captured);
        delErr += std::fabs(lastDelErr); ++delN;
      }
      down.pop_front();
    }
    if (t >= next1005) { next1005 = t + 1; for (uint8_t c : make1005(toEcef(site))) tr->gnssByte(c, t); }

    // ---- truth: where is the beam, where is the drone
    const Vec3 dir = rotUpTo(rotZ(p, -truth.north), truth.up);
    double az, el; truth.offset(dir, pan.pos, tilt.pos - beamSkew, az, el);
    if (t >= nextSig) {
      nextSig = t + 0.2; fade = fade * std::exp(-0.2 / 2.0) + rng.gauss(1.5) * std::sqrt(1 - std::exp(-0.4 / 2.0));
      const double r = std::max(1.0, p.norm());
      const double pw = 2.0 - 20 * std::log10(r) - beamLoss(cfg, az, el) + fade + rng.gauss(1.5);
      sig.push_back({t + sigLat, std::round(pw)});
    }
    while (!sig.empty() && sig.front().first <= t) { if (sc.signalWorks) tr->signal(sig.front().second, t); sig.pop_front(); }

    // ---- sensors and the core
    s.pan = noisyEnc(pan.pos); s.tilt = noisyEnc(tilt.pos);
    const double te = tilt.pos - truth.tiltZero;
    s.gyro = Vec3{tilt.vel, pan.vel * std::sin(te), pan.vel * std::cos(te)} + gyroBias + Vec3{rng.gauss(0.002), rng.gauss(0.002), rng.gauss(0.002)};
    s.accel = rotX(rotZ(truth.up, -pan.pos), -te) + accBias + Vec3{rng.gauss(0.004), rng.gauss(0.004), rng.gauss(0.004)};
    s.panSteps = stepsP * stepA; s.tiltSteps = stepsT * stepA;
    if (k % 10 == 0) tr->slow(t);
    const Drive d = tr->fast(s, t, dt);
    const double np = std::round(d.pan / stepA), nt = std::round(d.tilt / stepA);

    // ---- wind on the panel, hand estimate from the CAD notes: SF 2.7 pan and 3.1 tilt at 18 m/s
    if (k % 10 == 0) {
      turb = turb * std::exp(-0.01 / 1.5) + rng.gauss(0.15 * sc.wind) * std::sqrt(1 - std::exp(-0.02 / 1.5));
      swirl = swirl * std::exp(-0.01 / 0.5) + rng.gauss(0.35) * std::sqrt(1 - std::exp(-0.02 / 0.5));
      if (t > nextGust) { gustT = t; gustLen = rng.range(2, 6); gustA = rng.range(3, 7) * std::max(1.0, sc.wind / 8); nextGust = t + gustLen + rng.range(4, 15); }
    }
    const double gust = (t - gustT < gustLen) ? gustA / 2 * (1 - std::cos(2 * kPi * (t - gustT) / gustLen)) : 0;
    const double U = std::max(0.0, sc.wind + turb + gust) * (sc.roof ? 1.2 : 1.0);
    const double rel = pan.pos - windDir;
    const double wp = 0.0042 * U * U * clampd(std::sin(2 * rel) + swirl, -1, 1), wt = 0.0036 * U * U * clampd(std::sin(2 * te) * std::cos(rel) + swirl, -1, 1);
    for (int i = 0; i < sub; ++i) {
      const double f = double(i + 1) / sub;
      pan.step((stepsP + std::round((np - stepsP) * f)) * stepA, wp, dt / sub);
      tilt.step((stepsT + std::round((nt - stepsT) * f)) * stepA, wt, dt / sub);
    }
    stepsP = np; stepsT = nt;

    // ---- score
    if (sc.verbose && tr->mode() != prev) { prev = tr->mode(); std::printf("%7.1f s  %-11s %s\n", t, modeName(prev), tr->status(t).note); }
    if (tr->mode() == Mode::FAULT) break;
    if (flying && k % 10 == 0) {
      const bool in = square(az / (cfg.beamAz / 2)) + square(el / (cfg.beamEl / 2)) <= 1;
      const double e = std::acos(clampd(std::cos(az) * std::cos(el), -1, 1)) * R2D;
      if (cut) { ++lossN; lossIn += in; res.lossMax = std::max(res.lossMax, e); }
      else {
        ++n; inN += in; errs.push_back(e); lossSum += beamLoss(cfg, az, el);
        if (leg + 1 >= legs.size()) { ++landN; landIn += in; }
      }
      const Status st = tr->status(t);
      if (csv && k % 50 == 0)
        std::fprintf(csv, "%.2f,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.0f,%.3f,%.4f,%.3f,%.3f\n", t, leg < legs.size() ? legs[leg].name : "end", modeName(tr->mode()),
                     p.x, p.y, p.z, pan.pos * R2D, tilt.pos * R2D, az * R2D, el * R2D, st.rssi,
                     wrapPi(tr->calibration().north + tr->align().north() - truth.north) * R2D, tr->align().delay(), st.panErr * R2D, st.tiltErr * R2D);
    }
  }
  if (csv) std::fclose(csv);
  res.delayErr = delN ? delErr / delN : 0; res.delayEnd = lastDelErr;
  if (n) {
    res.ok = true; res.inBeam = 100.0 * inN / n; std::sort(errs.begin(), errs.end()); res.p95 = errs[size_t(errs.size() * 0.95)];
    res.landing = landN ? 100.0 * landIn / landN : 0; res.meanLoss = lossSum / n;
  }
  if (lossN) res.lossInBeam = 100.0 * lossIn / lossN;
  res.northErr = wrapPi(tr->calibration().north + tr->align().north() - truth.north) * R2D;
  res.tiltErr = (tr->calibration().tiltZero + tr->align().tilt() - truth.tiltZero - beamSkew) * R2D;
  res.slipsPan = pan.slips; res.slipsTilt = tilt.slips; const Status st = tr->status(0); res.moves = st.largeMoves; res.last = st.mode; res.note = st.note;
  return res;
}
}  // namespace sim
