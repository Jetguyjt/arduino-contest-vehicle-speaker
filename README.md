# RevAlert

Motion-driven V8 sound for e-scooters and e-bikes.

E-scooters and e-bikes are near silent, so pedestrians don't hear them coming.
RevAlert is a little device that rides on the vehicle, senses motion with an
IMU (nothing attached to the wheel, so it works on any bike or scooter), and
plays an engine sound that revs up with speed - a pedestrian alert that's
also just fun.

The sound isn't a sample loop or a generic beep. It's a real Cadillac CT5-V
Blackwing V8 that I recorded and resynthesized: 48 harmonics per rpm with
measured amplitudes AND phases, plus the measured amount of turbulence. The
math behind that is in [how_it_works.md](how_it_works.md), and the whole
story of the project is in [log.md](log.md).

Built for the IEEE SSCS Arduino Contest 2026 ("Smart Solutions to Daily
Challenges").

## What's here

- `src/synth.py` - the desktop synth. Measures the harmonic recipe from the
  real recordings at startup, then an rpm slider plays the engine live.
- `data/processed_audio/` - the exhaust recordings (idle to 4000 rpm).
- `reference/` - real vs generated comparisons (waveform + fft overlays).
- `arduino/` - (coming) the UNO R4 WiFi build: wavetables generated from the
  measured recipe, audio out the 12-bit DAC, MPU-6050 motion sensing, LED
  matrix rev bar.

## Hardware

Arduino UNO R4 WiFi + MPU-6050 IMU + PAM8302 amp + 3W speaker, powered by a
USB battery bank, strapped to the vehicle.

## Run the desktop synth

```
python -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python src/synth.py
```
