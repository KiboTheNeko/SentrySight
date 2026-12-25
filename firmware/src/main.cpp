// SentrySight tracker on a Teensy 4.1. All decisions are made in lib/tracker_core.
// This file only moves data between the hardware and the core, and offers a small console.
#include <Arduino.h>
#include <EEPROM.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <SPI.h>
#include "board.h"
#include "drivers.h"
#include "tc_tracker.h"
using namespace tc;

static Config makeConfig() { Config c; return c; }            // settings live in tc_config.h
static const Config cfg = makeConfig();
static void uplink(void*, const uint8_t* d, size_t n) { if (LINK_SERIAL.availableForWrite() >= int(n)) LINK_SERIAL.write(d, n); }
static Tracker tracker(cfg, uplink, nullptr);
static const double STEP = 2 * kPi / (200.0 * cfg.microsteps * cfg.gearRatio);   // output angle of one step

// ---------------------------------------------------------------- saved settings
struct Saved {
  uint32_t magic; uint16_t panZero, vernierZero, tiltZero, pad; bool homed; Calibration cal; uint32_t check;
};
static Saved saved;
static uint32_t sumOf(const Saved& s) {
  uint32_t h = 2166136261u; const uint8_t* p = reinterpret_cast<const uint8_t*>(&s);
  for (size_t i = 0; i < offsetof(Saved, check); ++i) h = (h ^ p[i]) * 16777619u;
  return h;
}
static constexpr uint32_t MAGIC = 0x53534732;
static void save() { saved.magic = MAGIC; saved.check = sumOf(saved); EEPROM.put(0, saved); }
static void load() {
  EEPROM.get(0, saved);
  if (saved.magic != MAGIC || saved.check != sumOf(saved)) { memset(static_cast<void*>(&saved), 0, sizeof saved); saved.cal = Calibration(); }
}

// ---------------------------------------------------------------- 1 kHz loop, runs in an interrupt
static volatile bool openLoop = false, encFault = false; static volatile int32_t openPan = 0, openTilt = 0;
static volatile uint32_t beats = 0, worstUs = 0; static volatile bool panKnown = false;
static drv::Raw raw; static volatile uint32_t rawSeq = 0;
static Sensors shown;                                                        // for the console

static double angleOf(uint16_t r, uint16_t zero, int sign) { return wrapPi(sign * (int(r) - int(zero)) * 2 * kPi / 16384); }

static void controlIsr() {
  const uint32_t t0 = ARM_DWT_CYCCNT;
  const double t = drv::now();
  rawSeq = rawSeq + 1; raw = drv::read(); rawSeq = rawSeq + 1;
  static double panPrev = 0;
  const double p1 = angleOf(raw.pan, saved.panZero, board::PAN_ENC_SIGN);
  if (!panKnown) {
    // Two geared encoders together say which turn the pan axis is on, even right after power-up.
    const double lay = angleOf(raw.vernier, saved.vernierZero, board::VERNIER_SIGN);
    panPrev = vernierPan(p1, lay, cfg.vernierRatio, cfg.pan.posMin, cfg.pan.posMax); panKnown = true;
  } else panPrev += wrapPi(p1 - panPrev);
  Sensors s;
  s.pan = panPrev; s.tilt = angleOf(raw.tilt, saved.tiltZero, board::TILT_ENC_SIGN);
  if (s.tilt < -kPi / 2) s.tilt += 2 * kPi;                                  // range -90 to 270 deg
  s.gyro = raw.gyro; s.accel = raw.accel;
  s.panSteps = drv::position(0) * STEP; s.tiltSteps = drv::position(1) * STEP;
  const Drive d = tracker.fast(s, t, 1e-3);
  shown = s;
  if (!raw.encOk) encFault = true;
  if (openLoop) {
    drv::enable(true); drv::setTarget(0, openPan); drv::setTarget(1, openTilt);
  } else {
    const bool on = d.enable && raw.encOk;
    drv::enable(on);
    if (on) { drv::setTarget(0, int32_t(lround(d.pan / STEP))); drv::setTarget(1, int32_t(lround(d.tilt / STEP))); }
    else { drv::setTarget(0, drv::position(0)); drv::setTarget(1, drv::position(1)); }
  }
  beats = beats + 1;
  const uint32_t us = (ARM_DWT_CYCCNT - t0) / (F_CPU_ACTUAL / 1000000); if (us > worstUs) worstUs = us;
}
static drv::Raw rawNow() { drv::Raw r; uint32_t a; do { a = rawSeq; r = raw; } while ((a & 1) || a != rawSeq); return r; }

// ---------------------------------------------------------------- console
static bool logOn = false;
static void help() {
  Serial.println("start         full self-configuration, drone standing on the pad\n"
                 "start stored  track with the saved level and north\n"
                 "stop          motors off\n"
                 "status        everything at a glance        log    CSV line 10 times a second on/off\n"
                 "goto P T      move to pan and tilt encoder angles, degrees\n"
                 "north P B     pan angle P faces compass bearing B\n"
                 "sethome       with motors off: cable centred, panel level by eye\n"
                 "test          small moves that check motor, encoder and gyro directions\n"
                 "gnss setup    configure the LG290P as RTK base (once)\n"
                 "rssi -61      signal strength in dBm typed or sent by a PC");
}
static void feedAll();
static void pause(uint32_t ms) { const uint32_t t = millis(); while (millis() - t < ms) { feedAll(); drv::feedWatchdog(); } }

static void directionTest() {
  if (tracker.mode() != Mode::IDLE && tracker.mode() != Mode::FAULT) { Serial.println("stop first"); return; }
  const int32_t n = int32_t(5 * D2R / STEP);
  bool ok = true;
  openPan = drv::position(0); openTilt = drv::position(1); openLoop = true; pause(300);
  for (int a = 0; a < 2; ++a) {
    const Sensors s0 = shown; double g = 0, lay0 = rawNow().vernier;
    volatile int32_t& tgt = a ? openTilt : openPan; const int32_t start = tgt;
    for (int32_t i = 1; i <= n; ++i) {
      tgt = start + i; pause(3);
      const Vec3 w = shown.gyro; const double e = shown.tilt; g += a ? w.x : w.z * cos(e) + w.y * sin(e);
    }
    pause(200);
    const Sensors s1 = shown; const double enc = (a ? s1.tilt - s0.tilt : s1.pan - s0.pan) * R2D; g = g / n * R2D;
    Serial.printf("%s: motor +5.00 deg, encoder %+.2f deg, gyro average %+.2f deg/s\n", a ? "tilt" : "pan", enc, g);
    if (fabs(enc) < 2.5) { Serial.println("  FAIL: the encoder did not see the move. Check motor wiring, current and magnet"); ok = false; }
    else if (enc < 0) { Serial.printf("  FAIL: opposite directions. If the axis turned %s, flip the encoder sign in board.h, otherwise the motor sign\n", a ? "nose up" : "counter-clockwise seen from above"); ok = false; }
    else if (fabs(enc - 5) > 1) { Serial.println("  FAIL: wrong distance. Check microsteps, gear ratio and slipping"); ok = false; }
    if (fabs(g) < 0.8 || g * enc < 0) { Serial.println("  FAIL: gyro disagrees with the encoder. Fix IMU_AXIS / IMU_SIGN in board.h"); ok = false; }
    if (!a) {
      const double lay = wrapPi(board::VERNIER_SIGN * (rawNow().vernier - lay0) * 2 * kPi / 16384) * R2D;
      if (fabs(lay - enc * cfg.vernierRatio) > 6) { Serial.printf("  FAIL: second pan encoder moved %+.1f deg, expected %+.1f. If only the sign differs, flip VERNIER_SIGN\n", lay, enc * cfg.vernierRatio); ok = false; }
    }
    for (int32_t i = n; i >= 0; --i) { tgt = start + i; pause(1); }
  }
  openLoop = false;
  Serial.println(ok ? "PASS: also check that both moves were counter-clockwise (from above) and nose up" : "Do not use start until this passes");
}

static void gnssSetup() {
  auto say = [](const char* body) {
    char b[96]; const size_t n = nmeaCommand(b, sizeof b, body); GNSS_SERIAL.write(reinterpret_cast<uint8_t*>(b), n);
    Serial.printf("> %s", b); pause(300);
  };
  // Commands from the Quectel LG290P protocol specification.
  say("PQTMCFGRCVRMODE,W,2"); say("PQTMSAVEPAR"); say("PQTMSRR"); pause(4000);
  say("PQTMCFGSVIN,W,1,120,0,0,0,0"); say("PQTMCFGMSGRATE,W,GGA,1"); say("PQTMCFGMSGRATE,W,PQTMSVINSTATUS,1,1");
  say("PQTMCFGMSGRATE,W,RTCM3-1005,1"); say("PQTMSAVEPAR"); say("PQTMSRR");
  Serial.println("Done. The survey takes at least 2 minutes under open sky.");
}

static void printStatus() {
  const double t = drv::now(); const Status s = tracker.status(t);
  Serial.printf("%s: %s\n", modeName(s.mode), s.note);
  Serial.printf("  panel     pan %.2f  tilt %.2f deg   loop error %.2f / %.2f   lost steps seen %lu / %lu\n", s.pan * R2D, s.tilt * R2D, s.panErr * R2D, s.tiltErr * R2D, (unsigned long)s.skipsPan, (unsigned long)s.skipsTilt);
  Serial.printf("  drone     range %.1f m  elevation %.1f  bearing %.1f deg   fix type %d   last heard %.1f s ago\n", s.range, s.elevation * R2D, s.bearing * R2D, s.fixType, s.telemetryAge);
  Serial.printf("  delay     %.0f ms now, round trip %.0f ms, drone clock %s\n", s.delay * 1e3, s.roundTrip * 1e3, s.clockSynced ? "measured" : "NOT measured, using the set value");
  Serial.printf("  signal    %.0f dBm, %.1f s ago   trims: north %+.2f  tilt %+.2f deg  delay %+.0f ms   uncertainty %.2f deg\n", s.rssi, s.rssiAge, s.trimNorth * R2D, s.trimTilt * R2D, s.trimDelay * 1e3, s.trimSigma * R2D);
  const GnssBase& g = tracker.gnss();
  Serial.printf("  base      %s, survey %d s, %d satellites, corrections %lu good %lu bad\n", g.haveBase() ? "position known" : "surveying", g.surveySeconds, g.satellites, (unsigned long)g.rtcmGood, (unsigned long)g.rtcmBad);
  Serial.printf("  telemetry %lu good, %lu damaged   control loop at most %lu us\n", (unsigned long)tracker.mav().good, (unsigned long)tracker.mav().badCrc, (unsigned long)worstUs);
  worstUs = 0;
}

static void start(bool stored) {
  if (!saved.homed) { Serial.println("Run sethome and test first"); return; }
  if (stored && !(saved.cal.level && saved.cal.heading)) { Serial.println("Nothing saved yet: use start"); return; }
  encFault = false; if (stored) tracker.loadCalibration(saved.cal);
  tracker.begin(drv::now(), stored);
}

static void command(char* c) {
  double a, b;
  if (!strcmp(c, "start")) start(false);
  else if (!strcmp(c, "start stored")) start(true);
  else if (!strcmp(c, "stop")) tracker.stop();
  else if (!strcmp(c, "status")) printStatus();
  else if (!strcmp(c, "log")) logOn = !logOn;
  else if (!strcmp(c, "test")) directionTest();
  else if (!strcmp(c, "gnss setup")) gnssSetup();
  else if (!strcmp(c, "sethome")) {
    if (tracker.mode() != Mode::IDLE && tracker.mode() != Mode::FAULT) { Serial.println("stop first"); return; }
    const drv::Raw r = rawNow(); saved.panZero = r.pan; saved.vernierZero = r.vernier; saved.tiltZero = r.tilt;
    saved.homed = true; saved.cal = Calibration(); save(); panKnown = false; Serial.println("saved");
  }
  else if (sscanf(c, "goto %lf %lf", &a, &b) == 2) { if (saved.homed) tracker.goTo(a * D2R, b * D2R); else Serial.println("sethome first"); }
  else if (sscanf(c, "north %lf %lf", &a, &b) == 2) tracker.setNorth(a * D2R, b * D2R);
  else if (sscanf(c, "rssi %lf", &a) == 1) tracker.signal(a, drv::now());
  else if (*c) help();
}

// ---------------------------------------------------------------- inputs
static EthernetUDP udp; static bool netUp = false;
static void feedAll() {
  while (LINK_SERIAL.available()) tracker.telemetryByte(uint8_t(LINK_SERIAL.read()), drv::now());
  while (GNSS_SERIAL.available()) tracker.gnssByte(uint8_t(GNSS_SERIAL.read()), drv::now());
}
static void readNetwork() {
  if (!netUp || udp.parsePacket() <= 0) return;
  char b[48]; const int n = udp.read(b, sizeof b - 1); if (n <= 0) return; b[n] = 0;
  double v, age; const int k = sscanf(b, "RSSI %lf %lf", &v, &age);        // "RSSI -61" or "RSSI -61 0.25" (seconds old)
  if (k >= 1 && v < 0 && v > -120) tracker.signal(v, drv::now(), k == 2 ? age : -1);
}
static void readConsole() {
  static char line[64]; static size_t n = 0;
  while (Serial.available()) {
    const char c = char(Serial.read());
    if (c == '\n' || c == '\r') { line[n] = 0; n = 0; command(line); } else if (n < sizeof line - 1) line[n++] = c;
  }
}

static uint8_t linkRx[2048], linkTx[4096], gnssRx[4096];
void setup() {
  pinMode(board::DRIVER_EN, OUTPUT); drv::enable(false);
  pinMode(board::BUTTON, INPUT_PULLUP);
  Serial.begin(115200);
  LINK_SERIAL.begin(board::LINK_BAUD); LINK_SERIAL.addMemoryForRead(linkRx, sizeof linkRx); LINK_SERIAL.addMemoryForWrite(linkTx, sizeof linkTx);
  GNSS_SERIAL.begin(board::GNSS_BAUD); GNSS_SERIAL.addMemoryForRead(gnssRx, sizeof gnssRx);
  TMC_SERIAL.begin(115200);
  load(); delay(500);
  if (!drv::beginSensors()) Serial.println("gyro not found");
  if (!drv::beginTmc(board::TMC_PAN)) Serial.println("pan motor driver does not answer");
  if (!drv::beginTmc(board::TMC_TILT)) Serial.println("tilt motor driver does not answer");
  uint8_t mac[6]; for (int i = 0; i < 2; ++i) mac[i] = uint8_t(HW_OCOTP_MAC1 >> (8 - 8 * i)); for (int i = 0; i < 4; ++i) mac[i + 2] = uint8_t(HW_OCOTP_MAC0 >> (24 - 8 * i));
  Ethernet.init(board::CS_ETH); Ethernet.begin(mac, IPAddress(board::IP), IPAddress(board::GATEWAY), IPAddress(board::GATEWAY), IPAddress(board::MASK));
  netUp = Ethernet.hardwareStatus() != EthernetNoHardware;
  if (netUp) udp.begin(board::SIGNAL_PORT); else Serial.println("W5500 not found: signal strength only over USB");
  drv::beginSteppers(controlIsr); delay(50);
  const bool recovered = drv::wasWatchdogReset();
  drv::beginWatchdog();
  // After a crash in flight, go straight back to work. After a normal power-up, wait for a person.
  if (recovered && saved.homed && saved.cal.heading) { Serial.println("watchdog restart: resuming"); start(true); }
  Serial.println("SentrySight tracker ready. Type help");
}

void loop() {
  static double nextSlow = 0, nextLog = 0; static uint32_t lastBeat = 0;
  feedAll(); readNetwork(); readConsole();
  const double t = drv::now();
  if (t >= nextSlow) {
    nextSlow = t + 0.01;
    if (encFault) { tracker.fault("encoder not answering"); encFault = false; }
    tracker.slow(t);
    if (tracker.calibrationChanged()) { saved.cal = tracker.calibration(); save(); }
    // A press longer than 50 ms toggles between running and stopped.
    static int held = 0; held = digitalReadFast(board::BUTTON) ? 0 : held + 1;
    if (held == 5) { if (tracker.mode() == Mode::IDLE || tracker.mode() == Mode::FAULT) start(false); else tracker.stop("button"); }
  }
  if (logOn && t >= nextLog) {
    nextLog = t + 0.1; const Status s = tracker.status(t);
    Serial.printf("%.2f,%s,%.2f,%.2f,%.3f,%.3f,%.1f,%.2f,%.2f,%.0f,%.3f,%.3f,%.3f,%.3f\n", t, modeName(s.mode), s.pan * R2D, s.tilt * R2D, s.panErr * R2D, s.tiltErr * R2D,
                  s.range, s.elevation * R2D, s.bearing * R2D, s.rssi, s.trimNorth * R2D, s.trimTilt * R2D, s.trimDelay, s.delay);
  }
  if (beats != lastBeat) { lastBeat = beats; drv::feedWatchdog(); }        // fed only while both loops run
}
