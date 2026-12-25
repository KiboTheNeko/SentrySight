// Quick checks of the core. Reference bytes come from pymavlink and from the published RTCM 1005 example.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "tc_tracker.h"
using namespace tc;

static int failed = 0, passed = 0;
#define CHECK(c) do { if (c) ++passed; else { ++failed; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static std::vector<uint8_t> hex(const char* s) {
  std::vector<uint8_t> v;
  for (; s[0] && s[1]; s += 2) v.push_back(uint8_t(std::strtol(std::string(s, 2).c_str(), nullptr, 16)));
  return v;
}
static int feed(MavParser& p, const std::vector<uint8_t>& b) { int n = 0; for (uint8_t c : b) n += p.feed(c); return n; }

static const char* GPI2 = "fd1c000000010121000040e20100b0a12c0e7003e335aa3700002c0100000002acfee7ff2823fe97";
static const char* GPI1 = "fe1c0001012140e20100b0a12c0e7003e335aa3700002c0100000002acfee7ff2823fdfb";
static const char* RAW = "fd220000000101180000404b4c0000000000b0a12c0e7003e335b03600003c005a00f40100000615c063ffffff74";
static const char* TSYNC = "fd0c00000001016f00008b82d98ffb080000d20296491d1e";
static const char* ATT = "fd1000000001011e000001000000cdcccc3dcdcc4c3e9a99993eefad";   // a message the tracker does not use

static void mavlink() {
  MavParser p;
  CHECK(feed(p, hex(GPI2)) == 1 && p.message().get<uint32_t>(0) == 123456 && p.message().get<int32_t>(4) == 237806000 && p.message().get<int16_t>(22) == -340);
  CHECK(feed(p, hex(GPI1)) == 1 && p.message().get<int32_t>(12) == 14250);
  CHECK(feed(p, hex(ATT)) == 0 && p.badCrc == 0);
  CHECK(feed(p, hex(RAW)) == 1 && p.message().get<uint8_t>(28) == 6 && p.message().get<int32_t>(30) == -40000);
  CHECK(feed(p, hex(TSYNC)) == 1 && p.message().get<int64_t>(0) == 9876543210123LL && p.message().get<int64_t>(8) == 1234567890);
  auto bad = hex(GPI2); bad[15] ^= 4;
  CHECK(feed(p, bad) == 0);
  // Noise with stray start bytes, then good frames: the parser must recover.
  std::mt19937 g(1); int got = 0;
  for (int i = 0; i < 300; ++i) { for (int k = 0; k < int(g() % 6); ++k) p.feed(uint8_t(g())); got += feed(p, hex(GPI2)); }
  CHECK(got > 200);
  MavWriter w; w.sysid = 1; w.compid = 1; uint8_t o[300];
  size_t n = w.timesync(o, 9876543210123LL, 1234567890);
  CHECK(std::vector<uint8_t>(o, o + n) == hex(TSYNC));
  // Corrections: any length must come back out unchanged.
  for (size_t len : {25u, 180u, 181u, 360u, 540u, 719u, 720u}) {
    std::vector<uint8_t> in(len), out; for (auto& b : in) b = uint8_t(g());
    MavParser q; bool closed = false;
    CHECK(w.rtcm(in.data(), len, [&](const uint8_t* f, size_t m) {
      for (size_t i = 0; i < m; ++i) if (q.feed(f[i])) {
        const auto& r = q.message(); const uint8_t fl = r.payload[0], k = r.payload[1];
        out.insert(out.end(), r.payload + 2, r.payload + 2 + k); closed = !(fl & 1) || k < 180 || ((fl >> 1) & 3) == 3;
      }
    }));
    CHECK(out == in && closed);
  }
}

static void gnss() {
  GnssBase g; int n = 0;
  for (uint8_t c : hex("d300133ed7d30202980edeef34b4bd62ac0941986f33360b98")) n += g.feed(c) == GnssBase::RTCM;
  CHECK(n == 1 && g.haveBase());
  CHECK(near(g.baseEcef().x, 1114104.5999, 1e-3) && near(g.baseEcef().y, -4850729.7108, 1e-3) && near(g.baseEcef().z, 3975521.4643, 1e-3));
  char b[96]; nmeaCommand(b, sizeof b, "PQTMCFGRCVRMODE,W,2"); CHECK(!std::strcmp(b, "$PQTMCFGRCVRMODE,W,2*29\r\n"));
  nmeaCommand(b, sizeof b, "PQTMSVINSTATUS,1,1000,2,,01,87,120,1.0,2.0,3.0,0.75");
  for (const char* p = b; *p; ++p) g.feed(uint8_t(*p));
  CHECK(g.surveyState == 2 && g.surveySeconds == 87 && near(g.surveyAccuracy, 0.75, 1e-9));
}

static void geometry() {
  const Geodetic a{23.7806 * D2R, 90.407 * D2R, 12};
  const Geodetic b = fromEcef(toEcef(a)); CHECK(near(a.lat, b.lat, 1e-13) && near(a.h, b.h, 1e-6));
  LocalFrame f; f.set(a); const Vec3 e = f.toEnu({a.lat + 100 / 6335439.0, a.lon, 12});
  CHECK(near(e.y, 100, 0.5) && near(e.x, 0, 1e-6) && near(e.z, 0, 0.01));
  Mount m; m.north = 40 * D2R; m.tiltZero = 2 * D2R; m.up = Vec3{0.02, -0.03, 1}.unit(); m.antenna = {0, -0.5, 0};
  const Vec3 p{30, 50, 20}, d = m.toMast(p);
  const double pan = std::atan2(-d.x, d.y), tilt = bestTilt(d, pan) + m.tiltZero;
  double az, el; m.offset(d, pan, tilt, az, el); CHECK(near(az, 0, 1e-9) && near(el, 0, 1e-9));
  m.offset(d, pan + kPi, kPi - (tilt - m.tiltZero) + m.tiltZero, az, el); CHECK(near(az, 0, 1e-9) && near(el, 0, 1e-9));  // flipped
  Mount q = m; q.north = 0; CHECK(near(wrapPi(northFromPan(q, p, pan) - m.north), 0, 1e-9));
  // Every pan angle must be recovered from the two geared encoders, with 0.3 deg of error on each.
  bool ok = true;
  for (double x = -269; x <= 269; x += 0.5)
    for (double err : {-0.3, 0.3}) ok &= near(vernierPan(wrapPi(x * D2R), wrapPi((x * 4.6875 + err) * D2R), 4.6875, -270 * D2R, 270 * D2R), x * D2R, 1e-6);
  CHECK(ok);
}

static void levelFit() {
  std::mt19937 g(3); std::normal_distribution<double> n(0, 0.0005);
  Mount t; t.up = Vec3{0.021, -0.015, 1}.unit(); t.tiltZero = -2.3 * D2R; LevelFit f;
  for (int i = 0; i < 16; ++i) {
    const double p = (-157.5 + 45 * (i % 8)) * D2R, e = (i < 8 ? 20 : 160) * D2R;
    f.add(p, e, rotX(rotZ(t.up, -p), -(e - t.tiltZero)) + Vec3{0.01 + n(g), -0.02 + n(g), 0.015 + n(g)});
  }
  Vec3 up; double z, rms; CHECK(f.solve(up, z, rms)); CHECK((up - t.up).norm() < 0.02 * D2R && near(z, t.tiltZero, 0.02 * D2R));
}

static void clockSync() {
  std::mt19937 g(5); std::exponential_distribution<double> q(1 / 0.03);
  ClockSync c;
  for (int i = 0; i < 40; ++i) { const double t = i, up = 0.08 + q(g), dn = 0.08 + q(g); c.onReply(t, t + up + dn, t + up + 1000); }
  CHECK(near(c.toLocal(1050.0, 0.15), 50.0, 0.015));
  ClockSync d; for (int i = 0; i < 300; ++i) d.onStamp(i * 0.1 + 0.15 + q(g), i * 0.1 + 1000);
  CHECK(near(d.toLocal(1030.0, 0.15), 30.0, 0.01));
}

static void filter() {
  Config c; DroneEstimator e(c); std::mt19937 g(9); std::normal_distribution<double> n(0, 1); double worst = 0;
  auto truth = [](double t) { return Vec3{30 * std::cos(0.3 * t), 30 * std::sin(0.3 * t), 20 + t}; };
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1; const Vec3 p = truth(t), v{-9 * std::sin(0.3 * t), 9 * std::cos(0.3 * t), 1};
    e.update(t, p + Vec3{n(g), n(g), n(g)} * (i == 100 ? 3 : 0.015), v + Vec3{n(g), n(g), n(g)} * 0.05, 6);   // one wild fix at i = 100
    if (i > 50 && i != 100) worst = std::fmax(worst, (e.posAt(t + 0.2) - truth(t + 0.2)).norm());
  }
  CHECK(worst < 0.35);
}

static void gains() {
  // Loss of the beam model must be 3 dB at the half-power edge the CPE710 data sheet gives.
  Config c; CHECK(near(beamLoss(c, 3.5 * D2R, 0), 3, 1e-9) && near(beamLoss(c, 0, 4.5 * D2R), 3, 1e-9));
}

int main() {
  mavlink(); gnss(); geometry(); levelFit(); clockSync(); filter(); gains();
  std::printf("%d checks passed, %d failed\n", passed, failed);
  return failed != 0;
}
