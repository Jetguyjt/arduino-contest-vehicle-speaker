"""Hear the motion->rpm feel before the hardware exists.

This is an exact port of the sketch's motion chain (revalert.ino, main loop):

    |accel| -> slow gravity baseline -> |buzz| minus deadband -> fast envelope
    -> leaky "speed" integrator -> t^0.7 curve -> idle..redline -> glide

run on a synthetic 18-second ride story (stand, push off, ride hard, hit a
few potholes, coast, stop). Outputs:

- reference/sim_motion.png - the whole chain, panel by panel
- reference/sim_ride.wav   - the ride rendered through the desktop synth,
                             so the feel is audible

Tune the constants here until the story feels right, then copy the block into
revalert.ino (the names match on purpose).

run it with:
    .venv/bin/python src/sim_motion.py
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent

# ---- the motion feel, EXACTLY as in revalert.ino (copy back after tuning)
GRAV_TRACK = 0.01     # gravity baseline tracker, per 10 ms tick
ENV_TRACK = 0.30      # buzz envelope smoothing, per 10 ms tick
DEADBAND = 0.010      # g of accel noise ignored (MPU-6050 idles ~4 mg rms)
SPEED_IN = 21.0       # how fast buzz builds "speed", 1/s
SPEED_LEAK = 1.5      # how fast it bleeds off, 1/s (idle ~1.5 s after stopping)
SPEED_FULL = 2.0      # speed value that means redline
RPM_CURVE = 0.7       # <1 lifts the midrange response
IDLE_RPM = 600.0
REDLINE = 6500.0
GLIDE = 0.22          # rpm glide per 10 ms tick
DT = 0.01             # 100 Hz control loop


def ride_story(rng):
    """(t, accel magnitude in g) for a plausible scooter ride. |accel| sits
    at 1 g when still; road buzz shows up as noise around it."""
    segs = [
        (3.0, 0.004, 0.0),    # standing there            (sigma_g, bump rate/s)
        (2.0, 0.030, 1.0),    # kick, rolling slow
        (7.0, 0.120, 2.0),    # riding hard
        (3.0, 0.040, 0.5),    # coasting down
        (3.0, 0.004, 0.0),    # stopped
    ]
    mag = []
    for dur, sigma, bumps in segs:
        n = int(dur / DT)
        m = 1.0 + rng.normal(0.0, sigma, n)
        for b in range(rng.poisson(bumps * dur)):
            m[rng.integers(0, n)] += rng.uniform(0.3, 0.6)   # pothole
        mag.append(m)
    mag = np.concatenate(mag)
    return np.arange(len(mag)) * DT, mag


def motion_chain(mag):
    """The sketch's loop(), verbatim, over the whole trace."""
    grav, energy, speed, cur = 1.0, 0.0, 0.0, IDLE_RPM
    buzz_t = np.empty_like(mag)
    energy_t = np.empty_like(mag)
    speed_t = np.empty_like(mag)
    rpm_t = np.empty_like(mag)
    for i, m in enumerate(mag):
        grav += (m - grav) * GRAV_TRACK
        buzz = max(abs(m - grav) - DEADBAND, 0.0)
        energy += (buzz - energy) * ENV_TRACK
        speed += (SPEED_IN * energy - SPEED_LEAK * speed) * DT
        speed = max(speed, 0.0)
        t = min(speed / SPEED_FULL, 1.0) ** RPM_CURVE
        target = IDLE_RPM + (REDLINE - IDLE_RPM) * t
        cur += (target - cur) * GLIDE
        buzz_t[i], energy_t[i], speed_t[i], rpm_t[i] = buzz, energy, speed, cur
    return buzz_t, energy_t, speed_t, rpm_t


def plot(t, buzz, energy, speed, rpm, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, ink2 = "#0b0b0b", "#52514e"
    c_rpm, c_buzz, c_energy, c_speed = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"

    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    fig.suptitle("motion -> rpm chain (constants as in revalert.ino)",
                 color=ink, fontsize=12)

    axes[0].plot(t, buzz, color=c_buzz, lw=0.8)
    axes[0].set_ylabel("buzz (g)", color=ink2)
    axes[0].set_title("what the IMU feels (|accel| - gravity, deadbanded)",
                      color=ink2, fontsize=9, loc="left")

    axes[1].plot(t, energy, color=c_energy, lw=1.8, label="energy (fast envelope)")
    axes[1].plot(t, speed, color=c_speed, lw=1.8, label="speed (leaky integrator)")
    axes[1].set_ylabel("level", color=ink2)
    axes[1].legend(loc="upper right", frameon=False, fontsize=8,
                   labelcolor=ink2)

    axes[2].plot(t, rpm, color=c_rpm, lw=1.8)
    axes[2].axhline(IDLE_RPM, color=ink2, lw=0.8, ls="--", alpha=0.5)
    axes[2].axhline(REDLINE, color=ink2, lw=0.8, ls="--", alpha=0.5)
    axes[2].text(t[-1], IDLE_RPM, " idle", color=ink2, fontsize=8, va="center")
    axes[2].text(t[-1], REDLINE, " redline", color=ink2, fontsize=8, va="center")
    axes[2].set_ylabel("rpm", color=ink2)
    axes[2].set_xlabel("seconds", color=ink2)

    for ax in axes:
        ax.grid(color="#e6e5e1", lw=0.6)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(ink2)
        ax.tick_params(colors=ink2, labelsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=150, facecolor="#fcfcfb")
    plt.close(fig)


def render_wav(t, rpm, out):
    """Push the rpm trajectory through the desktop synth, offline."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import soundfile as sf
    import synth

    synth.state["gain"] = 2.5
    synth.state["target_rot"] = synth.state["cur_rot"] = IDLE_RPM / 60.0
    blocks = []
    buf = np.zeros((synth.BLOCK, 1), dtype=np.float32)
    n_blocks = int(t[-1] * synth.SR / synth.BLOCK)
    for bi in range(n_blocks):
        sec = bi * synth.BLOCK / synth.SR
        synth.state["target_rot"] = np.interp(sec, t, rpm) / 60.0
        synth.callback(buf, synth.BLOCK, None, None)
        blocks.append(buf[:, 0].copy())
    sf.write(out, np.concatenate(blocks), synth.SR)


if __name__ == "__main__":
    rng = np.random.default_rng(23)
    t, mag = ride_story(rng)
    buzz, energy, speed, rpm = motion_chain(mag)

    png = ROOT / "reference" / "sim_motion.png"
    plot(t, buzz, energy, speed, rpm, png)
    print(f"wrote {png.relative_to(ROOT)}")

    for name, a, b in [("standing", 0, 3), ("push-off", 3, 5), ("riding", 5, 12),
                       ("coasting", 12, 15), ("stopped", 15, 18)]:
        m = (t >= a) & (t < b)
        print(f"  {name:9s} rpm {rpm[m].min():5.0f} .. {rpm[m].max():5.0f}")

    wav = ROOT / "reference" / "sim_ride.wav"
    render_wav(t, rpm, wav)
    print(f"wrote {wav.relative_to(ROOT)} - go listen (this is the ride)")
