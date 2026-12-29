#!/usr/bin/env python3
"""Two figures from the constants in wokwi/sketch.ino, nothing else.

1. docs/filter_response.png: the complementary filter from filterStep()
   (tau 0.10 s, 200 Hz step, alpha = tau/(tau+dt)) answering a synthetic
   30 degree step in the accelerometer angle at t = 1 s with the gyro
   reading zero, then the servo slew limit (90 deg/s at 50 Hz) on the
   base target 90 + roll. The input is made up for the plot and labelled
   as such; it is not a recording from an MPU-6050.
2. docs/wiring.png: block wiring using the pin names parsed out of the
   sketch. This is the reference pin map chosen for the Wokwi build, as
   the README says, not a recovered original.

    pip install matplotlib
    python3 tools/plot_filter_and_wiring.py
"""
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

ROOT = Path(__file__).resolve().parent.parent
SKETCH = (ROOT / "wokwi/sketch.ino").read_text()


def const(name, cast=float):
    m = re.search(rf"#define {name} ([0-9.]+)", SKETCH)
    if not m:
        raise SystemExit(f"{name} not found in wokwi/sketch.ino")
    return cast(m.group(1))


def pin(name):
    m = re.search(rf"#define {name} (P[A-Z][0-9]+)", SKETCH)
    if not m:
        raise SystemExit(f"{name} not found in wokwi/sketch.ino")
    return m.group(1)


def filter_figure(tau, period_us, slew_dps, servo_ms):
    dt = period_us / 1e6
    alpha = tau / (tau + dt)
    times, acc, fused = [], [], []
    angle = 0.0
    steps = int(2.5 / dt)
    for k in range(steps + 1):
        t = k * dt
        acc_angle = 30.0 if t >= 1.0 else 0.0  # synthetic input, see docstring
        if k == 0:
            angle = acc_angle
        else:
            # filterStep(): gyro term is zero for this input.
            angle = alpha * angle + (1 - alpha) * acc_angle
        times.append(t)
        acc.append(acc_angle)
        fused.append(angle)
    # Base servo: target 90 + clamp(roll, -60, 60), slewed at 90 deg/s, 50 Hz.
    servo_t, servo = [], []
    pos = 90.0
    max_step = slew_dps * servo_ms / 1000.0
    for k in range(int(2.5 * 1000 / servo_ms) + 1):
        t = k * servo_ms / 1000.0
        roll = fused[min(int(t / dt), len(fused) - 1)]
        target = max(30.0, min(150.0, 90.0 + max(-60.0, min(60.0, roll))))
        pos += max(-max_step, min(max_step, target - pos))
        servo_t.append(t)
        servo.append(pos)

    fig, (ax, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 5))
    ax.plot(times, acc, ls="--", color="0.55", label="accelerometer angle (synthetic step)")
    ax.plot(times, fused, color="#1f4e79", lw=1.8,
            label=f"complementary filter output (tau {tau:g} s, alpha {alpha:.3f})")
    ax.set_ylabel("roll (deg)")
    ax.set_title("Filter and servo response to a made-up 30 degree step\n"
                 "Constants from wokwi/sketch.ino; simulation, not sensor data",
                 fontsize=10, loc="left")
    ax.grid(alpha=0.25)
    ax.legend(frameon=False, fontsize=8)
    ax2.plot(servo_t, servo, color="#c55a11", lw=1.8, drawstyle="steps-post")
    ax2.set_ylabel("base servo (deg)")
    ax2.set_xlabel("time (s)")
    ax2.grid(alpha=0.25)
    fig.tight_layout()
    out = ROOT / "docs/filter_response.png"
    fig.savefig(out, dpi=180)
    print(f"wrote {out}; alpha={alpha:.4f}, fused at 1.5 s = "
          f"{fused[int(1.5 / dt)]:.2f} deg")


def wiring_figure():
    fig, ax = plt.subplots(figsize=(9, 4.6))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5)
    ax.axis("off")

    def box(x, y, w, h, text, fc="#eef3f8"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.06",
                                    fc=fc, ec="#1f4e79"))
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=9)

    def wire(x1, y1, x2, y2, text):
        ax.plot([x1, x2], [y1, y2], color="0.3", lw=1.2)
        ax.text((x1 + x2) / 2, (y1 + y2) / 2 + 0.14, text, ha="center", fontsize=8.5)

    box(0.3, 1.9, 2.0, 1.4, "MPU-6050\nI2C addr 0x68\nVCC 3V3")
    box(4.0, 1.4, 2.2, 2.4, "STM32F103C8T6\nBlue Pill\n200 Hz read\n50 Hz servo")
    box(7.8, 3.6, 1.9, 0.9, "SG90 base")
    box(7.8, 2.35, 1.9, 0.9, "SG90 shoulder")
    box(7.8, 1.1, 1.9, 0.9, "SG90 elbow")
    wire(2.3, 2.95, 4.0, 2.95, f"SCL {pin('SCL_PIN')}")
    wire(2.3, 2.35, 4.0, 2.35, f"SDA {pin('SDA_PIN')}")
    wire(6.2, 3.9, 7.8, 4.05, f"PWM {pin('SERVO_BASE_PIN')}")
    wire(6.2, 2.8, 7.8, 2.8, f"PWM {pin('SERVO_SHOULDER_PIN')}")
    wire(6.2, 1.7, 7.8, 1.55, f"PWM {pin('SERVO_ELBOW_PIN')}")
    ax.text(5, 0.55, "Servo V+ on 5V, common ground. Serial PA9 TX / PA10 RX.\n"
                     "Reference pin map chosen for the Wokwi build (the repo had no "
                     "original pin map). Schematic, not a photo of a built arm.",
            ha="center", fontsize=8.5, color="0.3")
    ax.set_title("Wiring as coded in wokwi/sketch.ino and wokwi/diagram.json",
                 fontsize=11, loc="left")
    fig.tight_layout()
    out = ROOT / "docs/wiring.png"
    fig.savefig(out, dpi=180)
    print(f"wrote {out}")


def main() -> int:
    filter_figure(const("FILTER_TAU_S"), const("IMU_PERIOD_US"),
                  const("SERVO_SLEW_DPS"), const("SERVO_PERIOD_MS"))
    wiring_figure()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
