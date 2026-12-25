// Direct hardware access: step pulses, encoders, gyro and the TMC2209 settings.
#pragma once
#include "tc_tracker.h"

namespace drv {
// ---- time that never wraps
double now();                       // seconds since power-on, safe from any context
// ---- steppers. step() pulses are made by a 100 kHz interrupt.
void beginSteppers(void (*control1kHz)());
void setTarget(int axis, int32_t steps);   // 0 = pan, 1 = tilt. Spread evenly over the next ms
int32_t position(int axis);
void enable(bool on);
// ---- sensors (call read() only from one place at a time)
struct Raw { uint16_t pan, vernier, tilt; tc::Vec3 gyro, accel; bool encOk, imuOk; };
bool beginSensors();                // true if the gyro answers
Raw read();
// ---- TMC2209
bool beginTmc(uint8_t address);     // true if the driver confirmed the settings
// ---- watchdog
bool wasWatchdogReset();
void beginWatchdog();
void feedWatchdog();
}  // namespace drv
