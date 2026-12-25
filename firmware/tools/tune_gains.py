#!/usr/bin/env python3
"""Stability margins and step response of one axis, for choosing the gains in tc_config.h.

Linear model from the SkyLock report (section 10.4): the stepper's magnetic spring and the
shaft act as springs in series, the panel is the mass, and 1.5 ms covers sampling and drive delay.
Needs numpy.   python3 tools/tune_gains.py
"""
import numpy as np

MOTOR_SPRING = 0.9 * 0.55 * 50 * 9.375**2     # Nm/rad at the output shaft
ROTOR = 8.2e-6 * 9.375**2                      # kg m2 at the output shaft
DELAY = 1.5e-3
f = np.logspace(-1, 2.3, 40000)
s = 2j * np.pi * f


def margins(J, K, kp, ki, kd, tau, zeta=0.02):
    k = K * MOTOR_SPRING / (K + MOTOR_SPRING)
    wn = np.sqrt(k / J)
    P = wn**2 / (s**2 + 2 * zeta * wn * s + wn**2)
    P = P * np.exp(-s * DELAY)
    inner = P / (1 + P * kd * s / (tau * s + 1))      # gyro loop closed first
    L = inner * (kp + ki / s) / s                     # then the PI loop, as in the report
    whole = P * ((kp + ki / s) / s + kd * s / (tau * s + 1))
    mag, ph = np.abs(L), np.unwrap(np.angle(L))
    ph -= 2 * np.pi * round((ph[0] + np.pi) / (2 * np.pi))
    down = np.where((mag[:-1] > 1) & (mag[1:] <= 1))[0]
    pm = min((180 + np.degrees(ph[i]) for i in down), key=lambda v: abs(v))
    re = np.where((L.imag[:-1] * L.imag[1:] < 0) & (L.real[:-1] < 0))[0]
    gm = min((-20 * np.log10(mag[i]) for i in re if mag[i] < 1), default=np.inf)
    peak = np.max(np.abs(1 / (1 + whole)))      # both loops together: 2 or less is robust
    return wn / 2 / np.pi, f[down[0]], gm, pm, peak


def step(J, K, kp, ki, kd, tau, target=np.radians(1), T=2.0, dt=5e-5):
    n = int(T / dt); th = w = rot = wr = 0.0; integ = base = wf = 0.0; cmd = 0.0; out = np.empty(n)
    buf = [0.0] * int(0.0015 / dt)
    for i in range(n):
        if i % 20 == 0:
            e = target - th; integ += ki * e * 1e-3; wf += (w - wf) * 1e-3 / (tau + 1e-3)
            base += (kp * e + integ) * 1e-3; cmd = base - kd * wf
        buf.append(cmd); c = buf.pop(0)
        tg = K * (rot - th) + 0.05 * (wr - w)
        wr += (MOTOR_SPRING * (c - rot) - tg - 0.4 * wr) / ROTOR * dt; rot += wr * dt
        w += tg / J * dt; th += w * dt; out[i] = th / target
    late = np.where(np.abs(out - 1) > 0.02)[0]
    return (out.max() - 1) * 100, (late[-1] + 1) * dt


if __name__ == "__main__":
    print(f"{'case':34}{'reson':>7}{'cross':>7}{'GM dB':>7}{'PM deg':>8}{'peak':>6}{'over %':>8}{'settle':>8}")
    for name, J, K, kp, ki, kd in [
        ("pan, SkyLock gains, SkyLock mass", 0.316, 400, 12, 30, 0.034),
        ("pan, SkyLock gains, new mass", 0.318, 400, 12, 30, 0.034),
        ("tilt, SkyLock gains, SkyLock mass", 0.0426, 300, 15, 45, 0.013),
        ("tilt, SkyLock gains, new mass", 0.0229, 300, 15, 45, 0.013),
        ("tilt, NEW gains, new mass", 0.0229, 300, 25, 75, 0.010),
    ]:
        m = margins(J, K, kp, ki, kd, 0.0015); o = step(J, K, kp, ki, kd, 0.0015)
        print(f"{name:34}{m[0]:7.1f}{m[1]:7.2f}{m[2]:7.1f}{m[3]:8.1f}{m[4]:6.2f}{o[0]:8.1f}{o[1]:8.2f}")
