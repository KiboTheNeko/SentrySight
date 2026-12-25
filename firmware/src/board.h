// Wiring and board settings for the Teensy 4.1. Change pins and directions here only.
// The Teensy's pins are 3.3 V. Never connect a 5 V signal to them.
#pragma once
#include <Arduino.h>

namespace board {
// Motor drivers (two TMC2209 on one UART line)
constexpr int PAN_STEP = 2, PAN_DIR = 3, TILT_STEP = 4, TILT_DIR = 5, DRIVER_EN = 6;
#define TMC_SERIAL Serial4          // TX pin 17 through 1 kOhm to PDN_UART, RX pin 16 straight to it
constexpr uint8_t TMC_PAN = 0, TMC_TILT = 1;   // set by MS1, MS2

// Telemetry link (HM30 ground unit) and GNSS base (LG290P)
#define LINK_SERIAL Serial2         // RX pin 7, TX pin 8
#define GNSS_SERIAL Serial3         // RX pin 15, TX pin 14
constexpr uint32_t LINK_BAUD = 115200, GNSS_BAUD = 460800;

// Sensors on SPI1: MOSI 26, MISO 1, SCK 27
constexpr int CS_IMU = 28, CS_PAN = 29, CS_VERNIER = 30, CS_TILT = 31;
// W5500 Ethernet on SPI: MOSI 11, MISO 12, SCK 13
constexpr int CS_ETH = 10;

constexpr int BUTTON = 21;          // to ground: press to start, press again to stop

// Signs. Run "test" on the serial monitor before the first start: it checks these.
constexpr int PAN_MOTOR_SIGN = 1, TILT_MOTOR_SIGN = 1;       // +1 or -1
constexpr int PAN_ENC_SIGN = 1, VERNIER_SIGN = 1, TILT_ENC_SIGN = 1;
// Gyro board axes -> panel axes (x = tilt axis, y = beam, z = up): source axis 0..2 and sign
constexpr int IMU_AXIS[3] = {0, 1, 2};
constexpr int IMU_SIGN[3] = {1, 1, 1};

// Motor current: IRUN 27 = 1.55 A rms on modules with 0.11 Ohm sense resistors.
constexpr uint8_t IRUN = 27, IHOLD = 24;

// Network for signal strength readings
constexpr uint8_t IP[4] = {192, 168, 0, 50}, MASK[4] = {255, 255, 255, 0}, GATEWAY[4] = {192, 168, 0, 254};
constexpr uint16_t SIGNAL_PORT = 14600;
}  // namespace board
