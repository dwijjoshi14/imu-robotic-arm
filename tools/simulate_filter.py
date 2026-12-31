#!/usr/bin/env python3
"""Filter simulation and wiring schematic for the IMU robotic arm.

The simulation drives the exact complementary filter from
include/imu_filter.h (tau 0.10 s, 200 Hz, 0.6 deg/s gyro deadband,
16384 LSB/g, 131 LSB per deg/s) with a simulated hand motion: roll and
pitch follow smooth swings, the accelerometer sees gravity rotated by
that tilt, and the gyro sees the tilt rate. Sensor noise and a constant
gyro bias are added with a fixed seed, and every sample is quantized to
the MPU-6050 register resolution before filtering, the same way the
firmware reads it.

Outputs:
  docs/filter_simulation.png    true tilt, filtered tilt, error, servos
  docs/simulation_results.json  parameters and measured error numbers
  docs/wiring.png               schematic drawn from the firmware pin map

    pip install matplotlib numpy
    python3 tools/simulate_filter.py
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parent.parent

# Filter and sensor constants, matching include/imu_filter.h.
TAU_S = 0.10
DT_S = 0.005            # 200 Hz sensor step
DEADBAND_DPS = 0.6
ACCEL_LSB_PER_G = 16384
GYRO_LSB_PER_DPS = 131
SERVO_SLEW_DPS = 90.0
SERVO_PERIOD_S = 0.020  # 50 Hz servo step

# Simulation parameters, stated so the run reproduces exactly.
SEED = 2026
DURATION_S = 12.0
ACCEL_NOISE_G = 0.01        # per axis, Gaussian
GYRO_NOISE_DPS = 0.5        # per axis, Gaussian
GYRO_BIAS_DPS = (1.0, -0.8)  # constant roll/pitch gyro bias


def true_tilt(t):
    """Hand motion: roll swings side to side, pitch nods and holds."""
    roll = 35.0 * math.sin(2 * math.pi * t / 4.0)
    pitch = 25.0 * math.sin(2 * math.pi * t / 6.0 + 0.7)
    roll_rate = 35.0 * (2 * math.pi / 4.0) * math.cos(2 * math.pi * t / 4.0)
    pitch_rate = 25.0 * (2 * math.pi / 6.0) * math.cos(2 * math.pi * t / 6.0 + 0.7)
    return roll, pitch, roll_rate, pitch_rate


def raw_sample(roll, pitch, roll_rate, pitch_rate, rng):
    r, p = math.radians(roll), math.radians(pitch)
    ax = -math.sin(p) + rng.normal(0, ACCEL_NOISE_G)
    ay = math.sin(r) * math.cos(p) + rng.normal(0, ACCEL_NOISE_G)
    az = math.cos(r) * math.cos(p) + rng.normal(0, ACCEL_NOISE_G)
    gx = roll_rate + GYRO_BIAS_DPS[0] + rng.normal(0, GYRO_NOISE_DPS)
    gy = pitch_rate + GYRO_BIAS_DPS[1] + rng.normal(0, GYRO_NOISE_DPS)
    # Quantize to register counts, as the firmware reads them.
    return (round(ax * ACCEL_LSB_PER_G), round(ay * ACCEL_LSB_PER_G),
            round(az * ACCEL_LSB_PER_G), round(gx * GYRO_LSB_PER_DPS),
            round(gy * GYRO_LSB_PER_DPS))


def run_simulation():
    rng = np.random.default_rng(SEED)
    steps = int(DURATION_S / DT_S)
    alpha = TAU_S / (TAU_S + DT_S)
    times, true_roll, true_pitch = [], [], []
    filt_roll, filt_pitch = [], []
    roll = pitch = 0.0
    for k in range(steps + 1):
        t = k * DT_S
        tr, tp, rr, pr = true_tilt(t)
        ax, ay, az, gx_raw, gy_raw = raw_sample(tr, tp, rr, pr, rng)
        ax_g, ay_g, az_g = (v / ACCEL_LSB_PER_G for v in (ax, ay, az))
        gx = gx_raw / GYRO_LSB_PER_DPS
        gy = gy_raw / GYRO_LSB_PER_DPS
        if abs(gx) < DEADBAND_DPS:
            gx = 0.0
        if abs(gy) < DEADBAND_DPS:
            gy = 0.0
        roll_acc = math.degrees(math.atan2(ay_g, az_g))
        pitch_acc = math.degrees(
            math.atan2(-ax_g, math.sqrt(ay_g ** 2 + az_g ** 2)))
        if k == 0:
            roll, pitch = roll_acc, pitch_acc
        else:
            roll = alpha * (roll + gx * DT_S) + (1 - alpha) * roll_acc
            pitch = alpha * (pitch + gy * DT_S) + (1 - alpha) * pitch_acc
        times.append(t)
        true_roll.append(tr)
        true_pitch.append(tp)
        filt_roll.append(roll)
        filt_pitch.append(pitch)

    # Servo outputs at 50 Hz through the same map and slew limit.
    servo_t, base, shoulder, elbow = [], [], [], []
    pos = [90.0, 90.0, 90.0]
    max_step = SERVO_SLEW_DPS * SERVO_PERIOD_S
    for k in range(int(DURATION_S / SERVO_PERIOD_S) + 1):
        t = k * SERVO_PERIOD_S
        idx = min(int(t / DT_S), steps)
        r = max(-60.0, min(60.0, filt_roll[idx]))
        p = max(-60.0, min(60.0, filt_pitch[idx]))
        targets = [max(30.0, min(150.0, 90.0 + r)),
                   max(20.0, min(160.0, 90.0 + p)),
                   max(15.0, min(165.0, 90.0 + 0.5 * (p + r)))]
        pos = [c + max(-max_step, min(max_step, tgt - c))
               for c, tgt in zip(pos, targets)]
        servo_t.append(t)
        base.append(pos[0])
        shoulder.append(pos[1])
        elbow.append(pos[2])

    err_roll = np.array(filt_roll) - np.array(true_roll)
    err_pitch = np.array(filt_pitch) - np.array(true_pitch)
    results = {
        "method": "simulation of the firmware complementary filter with "
                  "simulated hand motion, sensor noise, gyro bias and "
                  "register quantization",
        "parameters": {
            "seed": SEED, "duration_s": DURATION_S,
            "sensor_rate_hz": 1 / DT_S, "filter_tau_s": TAU_S,
            "gyro_deadband_dps": DEADBAND_DPS,
            "accel_noise_g_sigma": ACCEL_NOISE_G,
            "gyro_noise_dps_sigma": GYRO_NOISE_DPS,
            "gyro_bias_dps": list(GYRO_BIAS_DPS),
            "roll_swing_deg": 35.0, "pitch_swing_deg": 25.0,
        },
        "roll_rmse_deg": round(float(np.sqrt(np.mean(err_roll ** 2))), 3),
        "pitch_rmse_deg": round(float(np.sqrt(np.mean(err_pitch ** 2))), 3),
        "roll_max_error_deg": round(float(np.max(np.abs(err_roll))), 3),
        "pitch_max_error_deg": round(float(np.max(np.abs(err_pitch))), 3),
    }
    return (times, true_roll, true_pitch, filt_roll, filt_pitch,
            err_roll, err_pitch, servo_t, base, shoulder, elbow, results)


def simulation_figure(data):
    (times, tr, tp, fr, fp, er, ep, st, base, shoulder, elbow,
     results) = data
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9.5, 7))
    axes[0].plot(times, tr, color="0.6", lw=1.2, label="true roll")
    axes[0].plot(times, fr, color="#1f4e79", lw=1.6, label="filtered roll")
    axes[0].plot(times, tp, color="0.6", lw=1.2, ls="--", label="true pitch")
    axes[0].plot(times, fp, color="#c55a11", lw=1.6, label="filtered pitch")
    axes[0].set_ylabel("tilt (deg)")
    axes[0].set_title(
        "Complementary filter simulation, simulated hand motion with noise "
        "and gyro bias\n"
        f"tau {TAU_S:g} s at 200 Hz, roll RMSE {results['roll_rmse_deg']} deg, "
        f"pitch RMSE {results['pitch_rmse_deg']} deg",
        fontsize=10, loc="left")
    axes[0].grid(alpha=0.25)
    axes[0].legend(frameon=False, fontsize=8, ncol=4)
    axes[1].plot(times, er, color="#1f4e79", lw=1.0, label="roll error")
    axes[1].plot(times, ep, color="#c55a11", lw=1.0, label="pitch error")
    axes[1].axhline(0, color="0.6", lw=0.8)
    axes[1].set_ylabel("error (deg)")
    axes[1].grid(alpha=0.25)
    axes[1].legend(frameon=False, fontsize=8)
    axes[2].plot(st, base, label="base servo", lw=1.4)
    axes[2].plot(st, shoulder, label="shoulder servo", lw=1.4)
    axes[2].plot(st, elbow, label="elbow servo", lw=1.4)
    axes[2].set_ylabel("servo angle (deg)")
    axes[2].set_xlabel("time (s)")
    axes[2].grid(alpha=0.25)
    axes[2].legend(frameon=False, fontsize=8, ncol=3)
    fig.tight_layout()
    out = ROOT / "docs/filter_simulation.png"
    fig.savefig(out, dpi=180)
    print(f"wrote {out}")


def wiring_figure():
    """Schematic-style drawing: parts, pins, nets and power rails."""
    fig, ax = plt.subplots(figsize=(10, 5.6))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5.6)
    ax.axis("off")

    def part(x, y, w, h, title, fc="#eef3f8"):
        ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec="#1f4e79", lw=1.4))
        ax.text(x + w / 2, y + h - 0.26, title, ha="center", fontsize=9.5,
                fontweight="bold")

    def pin_left(x, y, label):
        ax.plot([x - 0.35, x], [y, y], color="0.25", lw=1.2)
        ax.text(x + 0.08, y, label, va="center", fontsize=8.5)

    def pin_right(x, y, label):
        ax.plot([x, x + 0.35], [y, y], color="0.25", lw=1.2)
        ax.text(x - 0.08, y, label, va="center", ha="right", fontsize=8.5)

    def net(x1, y1, x2, y2, label=""):
        ax.plot([x1, x2], [y1, y2], color="0.25", lw=1.2)
        if label:
            ax.text((x1 + x2) / 2, (y1 + y2) / 2 + 0.13, label,
                    ha="center", fontsize=8.5)

    # MPU-6050: power on the left, I2C on the right toward the MCU.
    part(0.6, 3.2, 1.9, 2.0, "MPU-6050")
    pin_left(0.6, 4.55, "VCC 3V3")
    pin_left(0.6, 4.05, "GND")
    pin_left(0.6, 3.55, "AD0 to GND")
    pin_right(2.5, 4.55, "SCL")
    pin_right(2.5, 4.05, "SDA")

    # Blue Pill.
    part(4.0, 1.7, 2.3, 3.5, "STM32F103C8T6")
    pin_left(4.0, 4.55, "PB6")
    pin_left(4.0, 4.05, "PB7")
    pin_left(4.0, 3.45, "3V3")
    pin_left(4.0, 2.95, "GND")
    for y, label in ((4.55, "PA6"), (3.85, "PA7"), (3.15, "PB0"),
                     (2.45, "PA9 TX"), (1.95, "PA10 RX")):
        pin_right(6.3, y, label)

    net(2.85, 4.55, 3.65, 4.55, "SCL")
    net(2.85, 4.05, 3.65, 4.05, "SDA")
    ax.text(3.25, 5.35, "I2C1, 400 kHz, addr 0x68\n4.7k pull-ups to 3V3",
            ha="center", fontsize=8.5, color="0.3")

    # Servos, one PWM net each from its TIM3 channel.
    servo_y = (4.55, 3.85, 3.15)
    for i, name in enumerate(("SG90 base", "SG90 shoulder", "SG90 elbow")):
        top = servo_y[i] + 0.32
        part(8.1, top - 0.95, 1.7, 0.95, name, fc="#fdf1e7")
        pin_left(8.1, servo_y[i], "PWM")
        pin_left(8.1, servo_y[i] - 0.42, "V+ 5V, GND")
        net(6.65, servo_y[i], 7.75, servo_y[i],
            f"TIM3 CH{i + 1}, 50 Hz")
    ax.text(7.2, 2.2, "serial telemetry\n115200 baud", ha="center",
            fontsize=8.5, color="0.3")
    ax.text(5, 0.85,
            "Power: MPU-6050 from the Blue Pill 3V3 rail. Servos from a "
            "separate 5 V BEC rail\nwith a bulk capacitor at the servo "
            "connector and a common ground with the Blue Pill.",
            ha="center", fontsize=9, color="0.25")
    ax.set_title("IMU robotic arm wiring schematic, pins as coded in "
                 "src/main.cpp", fontsize=11, loc="left")
    fig.tight_layout()
    out = ROOT / "docs/wiring.png"
    fig.savefig(out, dpi=180)
    print(f"wrote {out}")


def main():
    data = run_simulation()
    simulation_figure(data)
    wiring_figure()
    out = ROOT / "docs/simulation_results.json"
    out.write_text(json.dumps(data[-1], indent=2) + "\n")
    print(f"wrote {out}")
    print(json.dumps(data[-1], indent=2))


if __name__ == "__main__":
    main()
