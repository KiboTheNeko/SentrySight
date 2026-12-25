// Every number you may need to change for the real machine is in this file.
#pragma once
#include "tc_math.h"

namespace tc {

struct AxisConfig {
  double kp, ki, kd;       // 1/s, 1/s^2, s
  double iMax;             // integral clamp, rad/s
  double rateMax;          // rad/s at the output shaft
  double accelMax;         // rad/s^2 used by the planner and for large errors
  double posMin, posMax;   // rad, encoder frame
  double gyroTau;          // rate filter, s
};

struct Config {
  // Geometry -------------------------------------------------------------
  // GNSS antenna position seen from the point where the pan and tilt axes cross,
  // in the frame of the mast (y = pan encoder zero, z = up).
  Vec3 gnssAntenna{0.0, -0.5, 0.0};        // MEASURE THIS on the finished mast

  // Drive ------------------------------------------------------------------
  double gearRatio = 9.375;                // 15T:30T then 16T:75T
  double vernierRatio = 4.6875;            // layshaft turns per output turn (75/16)
  int microsteps = 16;                     // 0.012 deg per step at the output
  double skipThreshold = 1.05 * D2R;       // encoder against step count: 0.8 deg + 0.25 deg backlash

  // Gains: see README "Where the gains come from". ---------------------------
  AxisConfig pan {12.0, 30.0, 0.034, 6 * D2R, 180 * D2R, 250 * D2R, -270 * D2R, 270 * D2R, 0.0015};
  AxisConfig tilt{25.0, 75.0, 0.010, 8 * D2R, 180 * D2R, 600 * D2R,  -58 * D2R, 180 * D2R, 0.0015};

  // CPE710 beam: full width between the half-power points -----------------------
  double beamAz = 7.0 * D2R;
  double beamEl = 9.0 * D2R;

  // Telemetry delay ------------------------------------------------------------
  double assumedDelay = 0.15;              // s, used only until the drone's clock is measured
  double delaySigmaSynced = 0.05;          // s, left-over uncertainty after clock sync
  double delaySigmaUnsynced = 0.10;        // s
  double delayTrimMax = 0.25;              // s
  double motorDelay = 0.0;                 // s, extra lead for the drive

  // Drone motion filter ------------------------------------------------------
  double jerkDensity = 60.0;               // m^2/s^5
  double accelTau = 1.0;                   // s, how long an acceleration is assumed to last
  double velSigma = 0.10;                  // m/s
  int minFixForCalibration = 6;            // 6 = RTK fixed, 5 = float, 3 = plain GPS

  // Signal strength --------------------------------------------------------
  double rssiSigma = 3.0;                  // dB, includes slow fading
  double rssiLatency = 0.30;               // s from antenna to controller
  double ditherMax = 1.2 * D2R;
  double ditherMin = 0.3 * D2R;
  double ditherPeriod = 3.0;               // s
  double trimMax = 4.0 * D2R;

  // Loss handling --------------------------------------------------------------
  double telemetryTimeout = 1.5;           // s, then steer on signal strength alone
  double rssiTimeout = 2.0;                // s
  double giveUp = 30.0;                    // s in signal-only mode before holding still

  // Self-configuration ------------------------------------------------------
  double padStillTime = 30.0;              // s with the drone standing on the pad
  double coarseTime = 24.0, fineTime = 20.0;  // s; the fine sweep runs both ways
  double fineSpan = 12.0 * D2R;            // half width of the fine sweep
};

}  // namespace tc
