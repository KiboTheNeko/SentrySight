#include "drivers.h"
#include <SPI.h>
#include "board.h"
using namespace board;

namespace drv {
// ------------------------------------------------------------------ time
static volatile uint32_t lastCyc = 0; static volatile uint64_t cyc64 = 0;
double now() {
  uint32_t pm; __asm__ volatile("mrs %0, primask" : "=r"(pm)); __disable_irq();
  const uint32_t c = ARM_DWT_CYCCNT;
  cyc64 = cyc64 + uint32_t(c - lastCyc); lastCyc = c;
  const uint64_t v = cyc64;
  if (!pm) __enable_irq();
  return double(v) / double(F_CPU_ACTUAL);
}

// ------------------------------------------------------------------ steppers
// All IntervalTimers of the Teensy 4 share one interrupt, so they cannot interrupt each other.
// The 1 kHz loop therefore runs on a different, lower-priority interrupt line, which the step
// interrupt triggers every 100th tick. Step pulses keep coming while the loop computes.
struct Stepper { int step, dir, sign; volatile int32_t pos; volatile int32_t left; volatile int8_t d; volatile int32_t rate; int32_t acc; bool high; };
static Stepper ax[2] = {{PAN_STEP, PAN_DIR, PAN_MOTOR_SIGN, 0, 0, 1, 0, 0, false}, {TILT_STEP, TILT_DIR, TILT_MOTOR_SIGN, 0, 0, 1, 0, 0, false}};
static IntervalTimer stepTimer;
static const IRQ_NUMBER_t LOOP_IRQ = IRQ_GPT1;       // the GPT1 timer itself is not used

static FASTRUN void stepIsr() {
  static int n = 0;
  for (auto& a : ax) {
    if (a.high) { digitalWriteFast(a.step, LOW); a.high = false; }
    if (a.left > 0 && (a.acc += a.rate) >= 100) {
      a.acc -= 100; a.left = a.left - 1; a.pos = a.pos + a.d; digitalWriteFast(a.step, HIGH); a.high = true;
    }
  }
  if (++n >= 100) { n = 0; NVIC_SET_PENDING(LOOP_IRQ); }
}
void setTarget(int i, int32_t t) {
  Stepper& a = ax[i];
  __disable_irq();
  const int32_t diff = t - a.pos; const int8_t d = diff < 0 ? -1 : 1;
  if (d != a.d) { a.d = d; digitalWriteFast(a.dir, d * a.sign > 0 ? HIGH : LOW); }
  a.left = d * diff; if (a.left > 45) a.left = 45;   // 45 steps in 1 ms is far above the speed limit
  // Aim to finish inside 99 ticks. A pulse needs one tick high and one low, so 50 is the ceiling.
  a.rate = a.left + (a.left > 0);
  __enable_irq();
}
int32_t position(int i) { return ax[i].pos; }
void enable(bool on) { digitalWriteFast(DRIVER_EN, on ? LOW : HIGH); }
void beginSteppers(void (*loop)()) {
  for (auto& a : ax) { pinMode(a.step, OUTPUT); pinMode(a.dir, OUTPUT); digitalWriteFast(a.dir, a.sign > 0 ? HIGH : LOW); }
  attachInterruptVector(LOOP_IRQ, loop); NVIC_SET_PRIORITY(LOOP_IRQ, 160); NVIC_ENABLE_IRQ(LOOP_IRQ);
  stepTimer.priority(32); stepTimer.begin(stepIsr, 10);
}

// ------------------------------------------------------------------ sensors
static const SPISettings ENC(1000000, MSBFIRST, SPI_MODE1), IMU(1000000, MSBFIRST, SPI_MODE0);
static uint16_t enc16(int cs, uint16_t w) {
  SPI1.beginTransaction(ENC); digitalWriteFast(cs, LOW); delayNanoseconds(400);
  const uint16_t r = SPI1.transfer16(w);
  delayNanoseconds(200); digitalWriteFast(cs, HIGH); SPI1.endTransaction(); delayNanoseconds(400);
  return r;
}
// AS5048A: each reply belongs to the request before it. 0xFFFF asks for the angle again.
static bool readEnc(int cs, uint16_t& out) {
  const uint16_t r = enc16(cs, 0xFFFF);
  if (__builtin_parity(r)) return false;
  if (r & 0x4000) { enc16(cs, 0x4001); enc16(cs, 0xFFFF); return false; }  // read and clear the error flag
  if (r == 0) return false;            // a dead or unplugged sensor also reads as all zeros
  out = r & 0x3FFF; return true;
}
static void imuWrite(uint8_t reg, uint8_t v) {
  SPI1.beginTransaction(IMU); digitalWriteFast(CS_IMU, LOW); SPI1.transfer(reg); SPI1.transfer(v);
  digitalWriteFast(CS_IMU, HIGH); SPI1.endTransaction();
}
static uint8_t imuRead(uint8_t reg) {
  SPI1.beginTransaction(IMU); digitalWriteFast(CS_IMU, LOW); SPI1.transfer(reg | 0x80); const uint8_t v = SPI1.transfer(0);
  digitalWriteFast(CS_IMU, HIGH); SPI1.endTransaction(); return v;
}
static bool imuFound = false;
bool beginSensors() {
  for (int cs : {CS_IMU, CS_PAN, CS_VERNIER, CS_TILT}) { pinMode(cs, OUTPUT); digitalWriteFast(cs, HIGH); }
  SPI1.begin(); delay(20);
  imuWrite(0x11, 0x01); delay(5);                      // ICM-42688-P: soft reset
  imuFound = imuRead(0x75) == 0x47;                    // WHO_AM_I
  imuWrite(0x4E, 0x0F); delay(1);                      // gyro and accelerometer in low-noise mode
  imuWrite(0x4F, 0x46); imuWrite(0x50, 0x46);          // 500 deg/s and 4 g, both at 1 kHz
  delay(50);
  uint16_t x; for (int cs : {CS_PAN, CS_VERNIER, CS_TILT}) { enc16(cs, 0x4001); readEnc(cs, x); }
  return imuFound;
}
Raw read() {
  static Raw r{};
  static int bad = 0;
  // One bad word is ignored and the last value kept. Ten in a row is a fault.
  const bool a = readEnc(CS_PAN, r.pan), b = readEnc(CS_VERNIER, r.vernier), c = readEnc(CS_TILT, r.tilt);
  bad = a && b && c ? 0 : bad + 1; r.encOk = bad < 10;
  uint8_t d[12];
  SPI1.beginTransaction(IMU); digitalWriteFast(CS_IMU, LOW); SPI1.transfer(0x1F | 0x80);
  for (uint8_t& v : d) v = SPI1.transfer(0);
  digitalWriteFast(CS_IMU, HIGH); SPI1.endTransaction();
  double v[6]; for (int i = 0; i < 6; ++i) v[i] = int16_t((d[2 * i] << 8) | d[2 * i + 1]);
  auto pick = [&](int off, double k) {
    return tc::Vec3{v[off + IMU_AXIS[0]] * IMU_SIGN[0] * k, v[off + IMU_AXIS[1]] * IMU_SIGN[1] * k, v[off + IMU_AXIS[2]] * IMU_SIGN[2] * k};
  };
  r.accel = pick(0, 1.0 / 8192); r.gyro = pick(3, tc::D2R / 65.536); r.imuOk = imuFound;
  return r;
}

// ------------------------------------------------------------------ TMC2209
static uint8_t tmcCrc(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; ++i) { uint8_t b = d[i]; for (int k = 0; k < 8; ++k) { crc = ((crc >> 7) ^ (b & 1)) ? uint8_t((crc << 1) ^ 7) : uint8_t(crc << 1); b >>= 1; } }
  return crc;
}
static void tmcWrite(uint8_t a, uint8_t reg, uint32_t v) {
  uint8_t d[8] = {0x05, a, uint8_t(reg | 0x80), uint8_t(v >> 24), uint8_t(v >> 16), uint8_t(v >> 8), uint8_t(v), 0};
  d[7] = tmcCrc(d, 7); TMC_SERIAL.write(d, 8); TMC_SERIAL.flush(); delay(2);
}
static bool tmcRead(uint8_t a, uint8_t reg, uint32_t& v) {
  while (TMC_SERIAL.available()) TMC_SERIAL.read();
  uint8_t d[4] = {0x05, a, reg, 0}; d[3] = tmcCrc(d, 3);
  TMC_SERIAL.write(d, 4); TMC_SERIAL.flush();
  uint8_t in[12]; int n = 0; const uint32_t t0 = millis();       // our own 4 bytes come back first
  while (n < 12 && millis() - t0 < 20) if (TMC_SERIAL.available()) in[n++] = uint8_t(TMC_SERIAL.read());
  if (n < 12 || tmcCrc(in + 4, 7) != in[11]) return false;
  v = (uint32_t(in[7]) << 24) | (uint32_t(in[8]) << 16) | (uint32_t(in[9]) << 8) | in[10]; return true;
}
bool beginTmc(uint8_t a) {
  uint32_t before = 0, after = 0;
  const bool heard = tmcRead(a, 0x02, before);
  tmcWrite(a, 0x00, 0x000001C4);                                 // settings over UART, 16 microsteps, SpreadCycle for torque
  tmcWrite(a, 0x10, (8u << 16) | (uint32_t(IRUN) << 8) | IHOLD); // currents
  tmcWrite(a, 0x6C, 0x14000053);                                 // 1/16 step, interpolated to 1/256 inside the chip
  return heard && tmcRead(a, 0x02, after) && uint8_t(after - before) == 3;   // it counted three good writes
}

// ------------------------------------------------------------------ watchdog
bool wasWatchdogReset() {
  static const bool r = SRC_SRSR & SRC_SRSR_WDOG_RST_B;
  static bool once = false; if (!once) { SRC_SRSR = SRC_SRSR; once = true; }   // write 1 to clear
  return r;
}
void beginWatchdog() {
  CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON); WDOG1_WMCR = 0;
  WDOG1_WCR = WDOG_WCR_WT(3) | WDOG_WCR_SRS | WDOG_WCR_WDA | WDOG_WCR_WDE;      // 2 s
  feedWatchdog();
}
void feedWatchdog() { WDOG1_WSR = 0x5555; WDOG1_WSR = 0xAAAA; }
}  // namespace drv
