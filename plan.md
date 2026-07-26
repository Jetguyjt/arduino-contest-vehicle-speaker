# RevAlert - build plan

Motion-driven V8 exhaust noisemaker for e-scooters/e-bikes.
IEEE SSCS Arduino Contest 2026 ("Smart Solutions to Daily Challenges").
Submission deadline: **Aug 1, 2026**. Registered on the contest site already.

---

## The idea

E-scooters and e-bikes are near-silent, so pedestrians don't hear them coming -
a real safety problem. RevAlert rides on the vehicle, senses motion with an
IMU, and plays an engine-like sound that revs up with speed: a pedestrian
alert that's also just fun. The sound is a real Cadillac CT5-V Blackwing V8,
resynthesized from recordings I analyzed (harmonic content, phases, and
turbulence measured per rpm). The whole prior project is the sound engine and
how_it_works.md is the submission's technical backbone.

Decisions locked in:
- **Motion sensing: IMU only** (MPU-6050 motion energy). Wheel-independent, so
  it works on any bike/scooter with zero install, and it demos indoors.
- **LED bar: built-in 12x8 matrix first**, external NeoPixel strip stretch
  goal only (strip updates can glitch the audio ISR - drop it if it clicks).
- **Hardware: full starter kit + genuine R4 WiFi** so the contest tutorial
  challenges are covered too (kit's UNO R3 runs tutorials in parallel).

---

## Hardware (order TODAY - 1-2 day shipping vs Aug 1 deadline, ~$115-130)

- **Arduino UNO R4 WiFi** (~$28) - RA4M1 Cortex-M4 48MHz + FPU + **12-bit DAC
  on A0** (audio) + **12x8 LED matrix** (rev bar). Do NOT substitute a classic
  Uno R3/ATmega - no DAC, can't do this.
- **Elegoo "Most Complete" / Ultimate starter kit** (~$60) - covers ALL 16
  tutorial challenges (servo, DC motor, LCD, keypad, 7-seg, buzzer,
  ultrasonic, DHT11, IR, tilt, its own MPU-6050) + breadboard, jumpers, pot,
  buttons, resistors, and a spare UNO R3.
- **PAM8302A mono amp breakout + 8 ohm 2-3W speaker** (~$12) - REQUIRED, the
  DAC can't drive a speaker on its own.
- **MPU-6050 3-pack** (~$10) - project sensor + spares; no time to re-order.
- **WS2812B NeoPixel strip** (~$12) - stretch goal only, order so it's on hand.
- **USB power bank + USB-C cable** - untethered power for riding (owned?).
  GOTCHA: bank must NOT auto-shutoff at low current draw - get one with a
  trickle/low-current mode, or bench-test the owned one for 10 min at idle.
- Also today, on the contest site: optionally request the free starter kit
  (parallel lottery, don't depend on it).

Assembly / mounting (not electronics, same order):
- **Soldering iron kit + solder** (~$20, if not owned) - GOTCHA: the PAM8302
  and most MPU-6050 boards ship with headers LOOSE, unusable with jumpers
  until soldered. Also needed for speaker wires + NeoPixel stretch.
- **Small plastic project box**, clear lid ideal (LED matrix shows through);
  holes for speaker, USB, straps.
- **Velcro cinch straps + zip ties** - mounts to any handlebar/frame = the
  "works on any vehicle" pitch, make it look clean for the video.
- **Double-sided foam tape / adhesive velcro** - boards + battery inside the
  box; foam under the enclosure doubles as tunable vibration damping for the
  IMU.
- **Hot glue gun + electrical tape** - strain relief, speaker mounting, and
  locking every breadboard jumper before the ride test (vibration WILL pop
  loose jumpers otherwise).
- Check a **USB-C cable** long enough to reach the power bank (kit cables
  are for the R3).

Wiring (final):
- A0 (DAC) -> PAM8302 IN+, PAM8302 IN- -> GND; amp OUT -> speaker; amp VIN -> 5V.
- MPU-6050: VCC->3V3, GND->GND, SDA->SDA, SCL->SCL (I2C).
- Pot -> A1 (volume), button -> D2 (mute).

---

## Software (build NOW, before parts arrive - zero hardware needed)

The desktop synth already measured the Blackwing recipe (in `src/synth.py`:
`RPMS`, `AMP_T`, `PHI_T`, `NOISE_T`, `BASES`). Reuse it directly.

**A. Wavetable generator** - `src/make_wavetables.py`
- For each measured rpm, render ONE FULL ENGINE CYCLE (two crank revs) of the
  tonal waveform from measured amps+phases, 512 samples int16. Partial k sits
  at k*(rpm/120) so it completes exactly k integer cycles per table - seamless
  by construction, and the firing-aligned phases mean adjacent tables
  crossfade coherently.
- One GLOBAL normalization across all tables (preserves loudness vs rpm);
  scale NOISE_T by the same factor.
- Write `arduino/revalert/wavetables.h`: PROGMEM tables + rpm axis + per-rpm
  noise level + firing-pulse envelope LUT + soft-clip LUT. ~10 KB, trivial
  for R4 flash.
- Verify: resynthesize from the int16 tables in python, compare rms/spectrum
  vs synth.py, write a wav and listen.

**B. Arduino sketch** - `arduino/revalert/revalert.ino` (mirrors the desktop
synth, all math from how_it_works.md sec 6):
- **Audio ISR** ~22 kHz (FspTimer) -> DAC: 32-bit fixed-point phase
  accumulator stepping at rpm/120 table-passes/sec; interpolate within the
  table AND crossfade the two nearest rpm tables (timbre morph). Add
  rpm-scaled pseudo-random noise (LCG + one-pole lowpass), pulsed by the
  firing envelope LUT at 8x table phase. Soft-clip LUT -> DAC.
- **Main loop** ~100 Hz: read MPU-6050 -> motion energy (accel magnitude,
  gravity removed, plus a leaky "speed" integrator) -> two-anchor map (rest ->
  600 idle, brisk -> 6500 redline) -> exponential glide (the desktop feel) ->
  ISR target. Always keep the idle floor while moving = the pedestrian alert.
- **LED matrix:** rev bar fills with rpm; flash near redline (~20 fps).
- **Controls:** volume pot, mute button.
- Compile-check now: `arduino-cli compile -b arduino:renesas_uno:unor4wifi`.

**C. Motion-feel simulator** - `src/sim_motion.py`
- Synthetic accel traces (push-off, cruise, stop) through the EXACT motion->rpm
  code planned for the sketch; plot rpm vs time and drive the desktop synth so
  the feel is audible before parts arrive. Tune constants here, copy to sketch.

---

## Tutorials + Proficiency Certificate (once kit arrives)

Certificate = watch the free tutorial videos, complete 10 of 16 challenges,
submit ONE <=5-min video showcasing them ("Submit Challenges" on the site).

The 10 (fastest wiring, all in kit): 1 Digital Outputs, 2 Digital Inputs,
3 Serial Bus, 4 Analog Inputs, 5 PWM, 7 Servo, 10 Piezo Buzzer, 12 Light,
14 Distance (ultrasonic), 16 Tilt & Acceleration (our MPU-6050 - doubles as
project bring-up). Backups if a part is DOA: 6 DC Motors, 9 LCD, 13 DHT11,
15 IR. Watch videos day 0-1 (no hardware needed); film challenges as one
batch on the kit's R3, ~30s each.

---

## Timeline (today ~Jul 25 -> Aug 1)

- **Day 0 (today):** order parts; repo cleanup (done); wavetables + full
  sketch written & compiling; motion sim; watch tutorial videos.
- **Day 1:** polish sketch, tune sim, draft writeup + storyboard both videos.
- **Days 2-3 (parts arrive):** wire, flash, bench test (shake -> revs + rev
  bar, no hum/clipping); batch the tutorial challenges on the R3; film + submit
  cert video.
- **Day 3-4:** tune motion feel + levels; mount on the scooter; ride & record;
  film 3-min project video.
- **Day 5 (buffer, <=Aug 1):** edit, final writeup, submit project >=1 day
  early.

---

## Deliverables

- **3-min project video** (required content: team intro, school/country, demo,
  one challenge faced + solution): safety problem -> the real-car story
  (recordings -> measured harmonics/phases -> wavetables, overlays from
  reference/) -> bench + ride demo -> challenge segment (e.g. measured phases
  surviving into int16 wavetables, or DAC/amp debugging).
- **Writeup** built on how_it_works.md; repo + wiring diagram.
- **Cert video** (separate, <=5 min, 10 challenges).

## Risks

1. Shipping (dominant) - order within hours; software-first hides the wait.
2. MCU audio gotchas (DAC scaling, amp hum, ISR timing) - most debug time here.
3. Motion->rpm feel - mitigated by the simulator before parts arrive.
4. Cert time-box - batched challenges, easiest 10.

## Status

- Repo cleaned for its new life as the RevAlert repo: notes squashed into
  log.md, OBD version + raw .MOVs + notebooks retired (old repo
  rpm-sound-synthesis has everything).
- Next: Software A (make_wavetables.py) then B (revalert.ino) then C (sim).
- Standing rule: no commits unless asked.
