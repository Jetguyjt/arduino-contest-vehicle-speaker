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
full analysis writeup lives in the original rpm-sound-synthesis project this
repo grew out of.

Built for the IEEE SSCS Arduino Contest 2026 ("Smart Solutions to Daily
Challenges").

## What's here

- `src/synth.py` - the desktop synth. Measures the harmonic recipe from the
  real recordings at startup, then an rpm slider plays the engine live.
- `data/processed_audio/` - the exhaust recordings (idle to 4000 rpm).
- `reference/` - real vs generated comparisons (waveform + fft overlays).
- `arduino/` - the UNO R4 WiFi firmware, three versions showing the build's
  progression. Each folder is a self-contained sketch (open the .ino, pick
  UNO R4 WiFi, upload):
  - `revalert_v1/` - the core: motion-sensed V8 sound, LED matrix rev bar,
    volume pot, mute button
  - `revalert_v2/` - adds the LCD dashboard, supercharger whine, ultrasonic
    pedestrian alert, RGB rev light
  - `revalert_v3/` - adds sensor self-healing: IMU dropout detection, I2C
    bus recovery, limp mode.
  - `revalert_v4/` - ergonomic controls: joystick (volume nudge + click-mute)
    and rotary encoder (sensitivity clicks + push = rev blip) replace the
    pot and button.
  - `revalert_v5/` - one joystick does everything (volume, sensitivity,
    single-click horn, double-click pedestrian-alert toggle) and the
    supercharger whine is synthesized inside the main speaker's audio
    engine - fits the contest's allowed-components list exactly.
  - `revalert_v6/` - final control layout: volume + sensitivity pots and
    four buttons (horn, mute, pedestrian-alert toggle, alert-range cycle),
    LED matrix disabled. This is the one on the device.

## Hardware

Arduino UNO R4 WiFi + MPU-6050 IMU + PAM8302 amp + 3W speaker (plus, from
v2 on: LCD1602, passive buzzer, HC-SR04, RGB LED), powered by a USB battery
bank, strapped to the vehicle.

## Run the desktop synth

```
python -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python src/synth.py
```
