"""Bake the measured Blackwing recipe into wavetables for the Arduino.

The desktop synth (synth.py) measures, per recorded rpm, the amplitude and
phase of 48 partials plus the broadband noise level. This script freezes that
recipe into wavetables.h in each arduino/revalert_v* sketch folder:

- one 512-sample int16 wavetable per measured rpm, holding ONE FULL ENGINE
  CYCLE (two crank revolutions). Partial k sits at k*(rpm/120), so over one
  engine cycle it completes exactly k integer cycles - the table is seamless
  by construction, and because the phases were re-referenced so the firing
  partial (k=8) is at phase zero, all seven tables are cycle-aligned and can
  be crossfaded without partials cancelling.
- the measured per-rpm noise levels,
- a firing-pulse envelope LUT (the exp(2.5*(cos-1)) "chuff" shape),
- a tanh LUT (the soft limiter),
- a gain that normalizes the firmware's integer noise generator to unit rms,
  so "noise level" means the same thing on the mcu as it does here.

Number format: Q13, i.e. desktop amplitude 1.0 = 8192. The loudest table
peaks around 1.3, comfortably inside int16, and keeping desktop units means
every gain number behaves exactly like it does in synth.py.

Everything is verified: the int16 tables are FFT'd and checked against the
measured amplitudes, and the whole integer ISR pipeline (phase accumulator,
interpolation, crossfade, noise, tanh) is simulated sample-for-sample to
render reference/firmware_sim.wav - listen to the Arduino before it exists.

run it with:
    .venv/bin/python src/make_wavetables.py
"""
import sys
from pathlib import Path

import numpy as np
import soundfile as sf

sys.path.insert(0, str(Path(__file__).resolve().parent))
import synth  # noqa: E402  - measures the recipes from the recordings at import

ROOT = Path(__file__).resolve().parent.parent
HEADER = ROOT / "arduino" / "revalert_v3" / "wavetables.h"   # v1/v2 get copies
SIM_WAV = ROOT / "reference" / "firmware_sim.wav"

WT_N = 512                # samples per table = one engine cycle = two revs
Q13 = 8192                # desktop amplitude 1.0 in the integer world
SR = 22050                # firmware sample rate
FIRE_N = 256              # firing-pulse envelope LUT length (one pulse period)
TANH_N = 1025             # tanh LUT: input -4.0..+4.0 in Q13, output +-2047


# ---------------------------------------------------------------- tables

def render_tables():
    """wave[n] = sum_k amp_k * sin(2*pi*k*n/N + phi_k), in int16 Q13.

    With table phase u = n/N spanning one engine cycle (ph = 4*pi*u), the
    desktop's sin((k/2)*ph + phi_k) becomes sin(2*pi*k*u + phi_k): partial k
    does exactly k cycles per table, integer by construction, no seams.
    """
    n = np.arange(WT_N)
    tables = np.empty((len(synth.RPMS), WT_N), dtype=np.int16)
    for i in range(len(synth.RPMS)):
        wave = np.zeros(WT_N)
        for ki, k in enumerate(synth.K):
            wave += synth.AMP_T[i, ki] * np.sin(
                2 * np.pi * k * n / WT_N + synth.PHI_T[i, ki])
        q = np.round(wave * Q13)
        assert np.abs(q).max() < 32000, (
            f"{synth.RPMS[i]:.0f} rpm table peaks at {np.abs(q).max():.0f}, "
            "Q13 doesn't fit int16 anymore - rescale needed")
        tables[i] = q.astype(np.int16)
    return tables


def fire_lut():
    """One firing pulse of exp(2.5*(cos-1)), Q15. Repeats 8x per table."""
    u = np.arange(FIRE_N) / FIRE_N
    env = np.exp(2.5 * (np.cos(2 * np.pi * u) - 1.0))
    return np.round(env * 32767).astype(np.int16)


def tanh_lut():
    """tanh over -4..+4 (Q13 in), scaled to the DAC's half-range (+-2047)."""
    x = np.linspace(-4.0, 4.0, TANH_N)
    return np.round(np.tanh(x) * 2047).astype(np.int16)


# ------------------------------------------------- the firmware noise bed

def lcg_step(s):
    """The mcu's random source: numerical recipes LCG, 32-bit wraparound."""
    return (1664525 * s + 1013904223) & 0xFFFFFFFF


def signed32(s):
    return s - (1 << 32) if s >= (1 << 31) else s


def bed_step(s, low):
    """One sample of the integer noise bed, exactly as the ISR computes it.

    raw: top 15 bits of the LCG as a signed value, +-16384 (Q14 white noise).
    low: one-pole lowpass, y += 0.1*(x - y), with 0.1 as 3277/32768.
    bed: the dark rumble plus 5% raw for air - same shape as synth.py.
    """
    s = lcg_step(s)
    raw = signed32(s) >> 17
    low = low + (((raw - low) * 3277) >> 15)
    bed = low + ((raw * 1638) >> 15)
    return s, low, bed


def measure_bed_gain():
    """Find the Q12 gain that makes the integer bed unit-rms in Q13, so
    bed * gain >> 12 has rms 8192 and the measured noise levels apply as-is."""
    s, low = 12345, 0
    acc, count = 0, 1 << 18
    for _ in range(count):
        s, low, bed = bed_step(s, low)
        acc += bed * bed
    rms = (acc / count) ** 0.5
    return int(round(Q13 * 4096 / rms)), rms


# ------------------------------------------------------------ the header

def emit_header(tables, fire, tanh_t, bed_gain):
    rpms = synth.RPMS.astype(int)
    noise_q13 = np.round(synth.NOISE_T * Q13).astype(np.int16)

    def rows(arr, per_line=12):
        lines = []
        for i in range(0, len(arr), per_line):
            lines.append("  " + ", ".join(f"{v:6d}" for v in arr[i:i + per_line]) + ",")
        return "\n".join(lines)

    parts = []
    parts.append(
        "// wavetables.h - generated by src/make_wavetables.py, do not edit.\n"
        "//\n"
        "// One 512-sample table per measured rpm of a real Cadillac CT5-V\n"
        "// Blackwing V8, holding one full engine cycle (two revolutions),\n"
        "// rendered from 48 measured partial amplitudes AND phases.\n"
        "// Units are Q13: desktop amplitude 1.0 = 8192. No PROGMEM needed -\n"
        "// on the RA4M1, const arrays live in flash already.\n"
        "\n"
        "#pragma once\n"
        "#include <stdint.h>\n"
        "\n"
        f"#define WT_N        {WT_N}      // samples per table (one engine cycle)\n"
        f"#define WT_COUNT    {len(rpms)}        // measured rpms\n"
        f"#define WT_Q13      {Q13}     // amplitude 1.0\n"
        f"#define WT_FIRE_N   {FIRE_N}      // firing-pulse LUT (8 pulses per table)\n"
        f"#define WT_TANH_N   {TANH_N}     // tanh LUT, input -4..+4 Q13, output +-2047\n"
        f"#define WT_BED_GAIN {bed_gain}    // Q12: makes the LCG noise bed unit-rms\n")
    parts.append("static const uint16_t WT_RPMS[WT_COUNT] = {"
                 + ", ".join(str(r) for r in rpms) + "};\n")
    parts.append("// measured broadband turbulence per rpm, Q13\n"
                 "static const int16_t WT_NOISE_Q13[WT_COUNT] = {"
                 + ", ".join(str(v) for v in noise_q13) + "};\n")
    waves = ",\n".join(f"  {{ // {rpms[i]} rpm\n" + rows(tables[i]) + "\n  }"
                       for i in range(len(rpms)))
    parts.append("static const int16_t WT_WAVES[WT_COUNT][WT_N] = {\n"
                 + waves + "\n};\n")
    parts.append("static const int16_t WT_FIRE_Q15[WT_FIRE_N] = {\n"
                 + rows(fire) + "\n};\n")
    parts.append("static const int16_t WT_TANH[WT_TANH_N] = {\n"
                 + rows(tanh_t) + "\n};\n")
    text = "\n".join(parts)
    HEADER.parent.mkdir(parents=True, exist_ok=True)
    HEADER.write_text(text)
    # keep every version's sketch folder in sync with the same tables
    for sib in sorted(HEADER.parent.parent.glob("revalert_v*")):
        (sib / "wavetables.h").write_text(text)
    return HEADER.stat().st_size


# -------------------------------------------------------------- verify

def verify_tables(tables):
    """FFT each int16 table: partial k must land exactly in bin k, at the
    measured amplitude. This catches any phase/scale/indexing mistake."""
    print("\n  rpm   rms err   worst partial err (amp > 1% of peak)")
    for i, rpm in enumerate(synth.RPMS):
        w = tables[i].astype(float) / Q13
        spec = np.fft.rfft(w) * 2.0 / WT_N
        got = np.abs(spec[synth.K])
        want = synth.AMP_T[i]
        rms_err = abs(np.sqrt(np.mean(w ** 2)) /
                      np.sqrt(np.sum(want ** 2) / 2) - 1)
        big = want > 0.01 * want.max()
        part_err = np.max(np.abs(got[big] - want[big]) / want[big])
        print(f"  {rpm:4.0f}   {rms_err * 100:5.2f}%   {part_err * 100:5.2f}%")
        assert rms_err < 0.02 and part_err < 0.03, "table doesn't match recipe"


# ------------------------------------ simulate the ISR, sample for sample

def simulate_firmware(tables, fire, tanh_t, bed_gain, gain=3.0):
    """Run the exact integer pipeline the Arduino will run and render a rev
    sweep to a wav - including v5's built-in supercharger whine (sine + 2nd
    harmonic tracking rpm, fading in 1600..3200). Python ints mimic C int32
    math (nothing overflows by design; the LCG wraps explicitly)."""
    sine = [int(round(8192 * np.sin(i * 2 * np.pi / 256))) for i in range(256)]
    profile = [(0.0, 600), (1.0, 600), (3.5, 6500), (4.0, 6500),
               (5.0, 2000), (5.5, 4000), (6.5, 600), (7.0, 600)]

    def target_rpm(t):
        for (t1, r1), (t2, r2) in zip(profile, profile[1:]):
            if t1 <= t <= t2:
                return r1 + (r2 - r1) * (t - t1) / max(t2 - t1, 1e-9)
        return profile[-1][1]

    n_samp = int(profile[-1][0] * SR)
    out = np.empty(n_samp, dtype=np.float32)
    gain_q8 = int(round(gain * 256))

    phase = 0            # 32-bit phase accumulator, one wrap = one engine cycle
    wphase = 0           # whine oscillator phase
    wstep, whine_q15 = 0, 0
    s, low = 99999, 0    # noise state
    cur = 600.0          # glided rpm
    wob = aj = 0.0       # pitch wobble / loudness unevenness (AR(1), like desktop)
    ctl_every = SR // 100
    step = j = 0
    w_q15 = nz_q13 = g_q8 = 0

    for i in range(n_samp):
        if i % ctl_every == 0:                     # ---- 100 Hz control tick
            cur += (target_rpm(i / SR) - cur) * 0.22
            s = lcg_step(s)
            u = signed32(s) / (1 << 31)            # uniform +-1
            wob = 0.95 * wob + 0.087 * u
            s = lcg_step(s)
            aj = 0.85 * aj + 0.26 * (signed32(s) / (1 << 31))
            rpm = cur * (1 + 0.02 * wob)
            step = int(rpm / 120.0 / SR * 4294967296.0) & 0xFFFFFFFF
            jj = int(np.clip(np.searchsorted(synth.RPMS, rpm) - 1,
                             0, len(synth.RPMS) - 2))
            w = float(np.clip((rpm - synth.RPMS[jj]) /
                              (synth.RPMS[jj + 1] - synth.RPMS[jj]), 0, 1))
            j, w_q15 = jj, int(w * 32767)
            nz = synth.NOISE_T[jj] * (1 - w) + synth.NOISE_T[jj + 1] * w
            nz_q13 = int(nz * Q13)
            g_q8 = int(gain_q8 * (1 + 0.3 * aj))
            wl = min(max((cur - 1600.0) / (3200.0 - 1600.0), 0.0), 1.0)
            whine_q15 = int(wl * 0.20 * 32767)
            wstep = int((300.0 + rpm * 0.5) / SR * 4294967296.0) & 0xFFFFFFFF

        # ---- audio rate, integer only from here (this IS the ISR)
        phase = (phase + step) & 0xFFFFFFFF
        idx = phase >> 23                          # top 9 bits: table index
        frac = (phase >> 7) & 0xFFFF               # next 16: interpolation
        i1 = (idx + 1) & (WT_N - 1)
        ta, tb = tables[j], tables[j + 1]
        a = ta[idx] + (((ta[i1] - ta[idx]) * frac) >> 16)
        b = tb[idx] + (((tb[i1] - tb[idx]) * frac) >> 16)
        tonal = a + (((b - a) * w_q15) >> 15)

        s, low, bed = bed_step(s, low)
        bed = (bed * bed_gain) >> 12               # unit-rms, Q13
        f = fire[(phase >> 21) & (FIRE_N - 1)]     # 8 pulses per engine cycle
        mod = 24576 + ((f * 8192) >> 15)           # 0.75 + 0.25*fire, Q15
        noise = (((bed * nz_q13) >> 13) * mod) >> 15

        wphase = (wphase + wstep) & 0xFFFFFFFF
        w1 = sine[wphase >> 24]
        w2 = sine[(wphase >> 23) & 255]
        whine = ((w1 + ((w2 * 13) >> 5)) * whine_q15) >> 15

        sig = ((tonal + noise + whine) * g_q8) >> 8
        sig = max(-32768, min(32767, sig))
        dac = tanh_t[(sig + 32768) >> 6]           # -4..+4 Q13 -> 1025 bins
        out[i] = dac / 2047.0

    sf.write(SIM_WAV, out, SR)
    return n_samp


if __name__ == "__main__":
    tables = render_tables()
    fire = fire_lut()
    tanh_t = tanh_lut()
    bed_gain, bed_rms = measure_bed_gain()
    print(f"noise bed rms {bed_rms:.0f} -> gain {bed_gain} (Q12)")

    size = emit_header(tables, fire, tanh_t, bed_gain)
    print(f"wrote {HEADER.relative_to(ROOT)} ({size / 1024:.1f} KB)")

    verify_tables(tables)

    n = simulate_firmware(tables.astype(int), fire.astype(int),
                          tanh_t.astype(int), bed_gain)
    print(f"\nsimulated {n} samples of the exact ISR pipeline "
          f"-> {SIM_WAV.relative_to(ROOT)} - go listen")
