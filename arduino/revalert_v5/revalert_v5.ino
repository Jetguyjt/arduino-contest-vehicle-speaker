/*
  RevAlert v5 - motion-driven Blackwing V8 for the Arduino UNO R4 WiFi.

  v5 = the contest-compliant version. One joystick does everything (Y axis =
  volume nudge, X axis = sensitivity nudge, single click = rev-blip horn,
  double click = pedestrian auto-alert on/off), and the
  supercharger whine is SYNTHESIZED inside the main speaker's audio engine -
  no buzzer, no encoder, no extra pots. Parts on the allowed list only:
  micro + breadboard + battery + amp/speaker + LCD + distance sensor +
  gyro/accel + joystick (= 2 pots + 1 button) + RGB LED + passives.

  E-scooters/e-bikes are near-silent; pedestrians don't hear them coming.
  This rides on the vehicle, senses motion with an MPU-6050 (nothing attached
  to the wheel, so it fits any bike/scooter), and plays a real measured
  Cadillac CT5-V Blackwing V8 that revs with speed. The sound engine mirrors
  the desktop synth (src/synth.py; the math writeup lives in the original
  rpm-sound-synthesis repo, how_it_works.md sec 6): wavetables
  rendered from 48 measured partial amplitudes+phases per rpm, crossfaded for
  timbre, plus the measured amount of turbulence pulsed at the firing rate.

  Wiring:
    A0 (DAC)   -> PAM8302 A+   (A- -> GND); amp out -> 8 ohm speaker; VIN -> 5V
    MPU-6050   -> VCC 3V3, GND, SDA -> SDA, SCL -> SCL  (A4/A5 are the same
                  bus - either pair of holes works, no code difference)
    joystick   -> +5V, GND, VRy -> A1 (volume), VRx -> A3 (sensitivity),
                  SW -> D2: single click = rev blip "horn", DOUBLE click =
                  pedestrian auto-alert on/off. Spring-centered: deflect =
                  value ramps, release = holds; dominant axis wins.
                  (controls dead mid-trip? flash v3: pot on A1 + button D2)
    LCD1602    -> RS D12, E D11, LCD D4..D7 -> D7 D6 D5 D4; VSS/RW/K -> GND,
                  VDD -> 5V, A -> 5V via 220R, V0 -> ~2.2k resistor to GND
    HC-SR04    -> VCC 5V, GND, TRIG D13, ECHO A2  (pedestrian sensor, fwd)
    RGB LED    -> R D3, G D9, B D10, each via 220R; common cathode -> GND
  Every extra is optional - absent hardware degrades gracefully.

  Board: arduino:renesas_uno:unor4wifi (needs the R4's 12-bit DAC - a classic
  UNO R3 cannot run this).
*/

#include <Wire.h>
#include "LiquidCrystal.h"   // vendored into the sketch - no library install
#include "FspTimer.h"
#include "Arduino_LED_Matrix.h"
#include "wavetables.h"

// ---- bench kill-switches: set any to 0 to rule that subsystem out fast
#define ENABLE_LCD    1
#define ENABLE_WHINE  1
#define ENABLE_SONAR  1   // runtime off-switch: double-click the joystick
#define ENABLE_RGB    1

// ---------------------------------------------------------------- tuning
// The sound
static const float SR_AUDIO   = 22050.0f;  // audio ISR rate
static const float IDLE_RPM   = 600.0f;    // measured Blackwing idle (40 Hz firing)
static const float REDLINE    = 6500.0f;
static const float MAX_GAIN   = 6.0f;      // full volume = drive hard into tanh
static const float VOL_DEFAULT= 3.0f;      // boot volume
static const float VOL_RATE   = 3.0f;      // gain change per second, full stick
static const float JOY_DIR    = 1.0f;      // -1 if volume up/down flipped
static const float SENS_DIR   = 1.0f;      // -1 if sens left/right flipped
static const float SENS_RATE  = 1.5f;      // sens change per second, full stick
static const float JOY_DEAD   = 0.18f;     // stick deadzone (spring-center slop)

// Motion feel - tuned in src/sim_motion.py first, then copied here.
// accel magnitude (g) -> high-passed "buzz" -> fast envelope -> leaky speed
static const float GRAV_TRACK = 0.01f;     // gravity baseline tracker, per 10 ms
static const float ENV_TRACK  = 0.30f;     // buzz envelope smoothing, per 10 ms
static const float DEADBAND   = 0.010f;    // g ignored (IMU noise ~4 mg rms)
static const float SPEED_IN   = 21.0f;     // how fast buzz builds "speed", 1/s
static const float SPEED_LEAK = 1.5f;      // bleed-off: idle ~1.5 s after stopping
static const float SPEED_FULL = 2.0f;      // redline speed at boot (the
                                           // joystick X axis adjusts it live)
static const float SENS_MIN   = 0.8f;      // floor: hair trigger. No ceiling -
                                           // dial it as unshakeable as you want
static const float RPM_CURVE  = 0.7f;      // <1 lifts the midrange response

static const uint32_t CTL_MS  = 10;        // 100 Hz control loop

// The extras
static const float PROX_CM    = 30.0f;    // pedestrian alert distance
static const float PROX_REV   = 3400.0f;   // rpm floor while warning someone
static const uint32_t PROX_HOLD_MS = 500; // keep warning after they clear
static const float WHINE_FROM = 1600.0f;   // supercharger whine fades in here...
static const float WHINE_FULL = 5000.0f;   // ...full strength by here
static const float WHINE_MAX  = 0.1f;     // whine level vs the engine (0..1)
static const float BLIP_RPM   = 4500.0f;   // single-click rev blip ("horn")
static const uint32_t BLIP_MS = 500;
static const uint32_t DBL_MS  = 400;       // double-click window, ped toggle

// Pins (A0 = DAC by use above)
static const int PIN_RGB_R = 3, PIN_RGB_G = 9, PIN_RGB_B = 10;
static const int PIN_TRIG = 13, PIN_ECHO = A2;
static const int PIN_JOY_Y = A1, PIN_JOY_X = A3, PIN_JOY_SW = 2;
static LiquidCrystal lcd(12, 11, 7, 6, 5, 4);   // RS, E, D4..D7

// ------------------------------------------------------- ISR shared state
// Main loop computes these at 100 Hz; the ISR only reads. Writes happen with
// interrupts off so the ISR never sees a torn update.
struct Ctl {
  uint32_t step;       // phase increment per sample (one wrap = one engine cycle)
  int32_t  w_q15;      // crossfade toward table j+1
  uint8_t  j;          // lower wavetable index
  int32_t  noise_q13;  // interpolated turbulence level
  int32_t  gain_q8;    // drive into the tanh, incl. loudness jitter
  uint32_t wstep;      // supercharger whine phase increment
  int32_t  whine_q15;  // whine level (0 below WHINE_FROM)
};
static volatile Ctl ctl = {0, 0, 0, 0, 0, 0, 0};

static FspTimer audioTimer;

// sine LUT for the whine oscillator, filled in setup() (Q13: 1.0 = 8192)
static int16_t SINE_Q13[256];

// --------------------------------------------------------------- the ISR
// ~2170 cycles available per sample at 48 MHz; this uses a small fraction.
// Integer only. Mirrors simulate_firmware() in make_wavetables.py exactly.
static void audioISR(timer_callback_args_t *) {
  static uint32_t phase = 0;              // Q32 engine-cycle phase
  static uint32_t lcg   = 99999;          // noise source
  static int32_t  lp    = 0;              // one-pole lowpass state

  phase += ctl.step;
  uint32_t idx  = phase >> 23;            // top 9 bits: table sample
  int32_t  frac = (phase >> 7) & 0xFFFF;  // next 16: interpolation

  const int16_t *ta = WT_WAVES[ctl.j];
  const int16_t *tb = WT_WAVES[ctl.j + 1];
  uint32_t i1 = (idx + 1) & (WT_N - 1);
  int32_t a = ta[idx] + (((ta[i1] - ta[idx]) * frac) >> 16);
  int32_t b = tb[idx] + (((tb[i1] - tb[idx]) * frac) >> 16);
  int32_t tonal = a + (((b - a) * ctl.w_q15) >> 15);

  // turbulence: white -> dark lowpass + 5% air -> unit rms -> measured level,
  // breathing with the firings (8 pulses per engine cycle)
  lcg = 1664525u * lcg + 1013904223u;
  int32_t raw = (int32_t)lcg >> 17;
  lp += ((raw - lp) * 3277) >> 15;
  int32_t bed = lp + ((raw * 1638) >> 15);
  bed = (bed * WT_BED_GAIN) >> 12;
  int32_t fire = WT_FIRE_Q15[(phase >> 21) & (WT_FIRE_N - 1)];
  int32_t mod  = 24576 + ((fire * 8192) >> 15);          // 0.75 + 0.25*fire
  int32_t noise = (((bed * ctl.noise_q13) >> 13) * mod) >> 15;

  // supercharger whine, synthesized into the same speaker: a sine tracking
  // rpm plus a quieter 2nd harmonic (the gear-mesh edge). No buzzer needed.
  static uint32_t wphase = 0;
  wphase += ctl.wstep;
  int32_t w1 = SINE_Q13[wphase >> 24];
  int32_t w2 = SINE_Q13[(wphase >> 23) & 255];           // 2x the pitch
  int32_t whine = ((w1 + ((w2 * 13) >> 5)) * ctl.whine_q15) >> 15;

  int32_t sig = ((tonal + noise + whine) * ctl.gain_q8) >> 8;
  if (sig < -32768) sig = -32768;
  if (sig >  32767) sig =  32767;
  // soft limiter -> 12-bit DAC, centered at 2048
  R_DAC->DADR[0] = 2048 + WT_TANH[(sig + 32768) >> 6];
}

static bool startAudio() {
  uint8_t type = GPT_TIMER;
  int8_t ch = FspTimer::get_available_timer(type);
  if (ch < 0) {
    ch = FspTimer::get_available_timer(type, true);   // steal a PWM timer
  }
  if (ch < 0) return false;
  if (!audioTimer.begin(TIMER_MODE_PERIODIC, type, (uint8_t)ch,
                        SR_AUDIO, 0.0f, audioISR, nullptr)) return false;
  if (!audioTimer.setup_overflow_irq()) return false;
  if (!audioTimer.open()) return false;
  return audioTimer.start();
}

// ------------------------------------------------------------- MPU-6050
static const uint8_t MPU_ADDR = 0x68;
static bool imuOk = false;
static uint8_t  imuFails = 0;        // consecutive failed reads
static uint32_t imuLastRetry = 0;
static uint16_t imuRecoveries = 0;   // how many times it healed itself

static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// A sensor that browns out mid-transaction can hold SDA low forever and take
// the whole bus hostage. The standard cure: manually clock SCL up to 9 times
// so the stuck slave finishes its byte and releases the line, then re-init.
// SCL is never driven high (open-drain style: pull low, release to pullups).
static void i2cBusClear() {
  Wire.end();
  pinMode(SDA, INPUT);
  pinMode(SCL, INPUT);
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    pinMode(SCL, OUTPUT);
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    pinMode(SCL, INPUT);
    delayMicroseconds(5);
  }
}

static bool imuInit() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                        // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDR, (uint8_t)1);
  if (!Wire.available() || (Wire.read() & 0x7E) != 0x68) return false;
  mpuWrite(0x6B, 0x00);                    // wake up
  mpuWrite(0x1C, 0x08);                    // accel +-4g (bumps clip +-2g)
  mpuWrite(0x1A, 0x03);                    // DLPF ~44 Hz: keep road buzz, drop hash
  return true;
}

// |accel| in g. Orientation-free: gravity contributes 1.0 no matter how the
// box is mounted, so (mag - slow baseline) is pure motion. Returns false on
// any bus trouble so the caller can count failures and heal.
static bool imuRead(float &mag) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDR, (uint8_t)6);
  if (Wire.available() < 6) return false;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float x = ax / 8192.0f, y = ay / 8192.0f, z = az / 8192.0f;
  mag = sqrtf(x * x + y * y + z * z);
  return true;
}

// ------------------------------------------------------------ LED matrix
static ArduinoLEDMatrix matrix;
static uint8_t grid[8][12];

static void drawRevBar(float t) {
  static uint8_t flashPhase = 0;
  memset(grid, 0, sizeof(grid));
  if (t > 0.95f && ((++flashPhase >> 1) & 1)) {
    memset(grid, 1, sizeof(grid));         // redline: flash everything
  } else {
    int cols = 1 + (int)(t * 11.0f + 0.5f);  // 1 column at idle = "alive"
    for (int c = 0; c < cols && c < 12; c++)
      for (int r = 0; r < 8; r++) grid[r][c] = 1;
  }
  matrix.renderBitmap(grid, 8, 12);
}

// ------------------------------------------------------------- main loop
static float grav = 1.0f, energy = 0.0f, speedI = 0.0f;
static float curRpm = IDLE_RPM, wob = 0.0f, aj = 0.0f, gain = 0.0f;
static uint32_t ctlLcg = 12345;

static float frand() {                     // uniform -1..1, cheap
  ctlLcg = 1664525u * ctlLcg + 1013904223u;
  return (int32_t)ctlLcg / 2147483648.0f;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_JOY_SW, INPUT_PULLUP);       // mute: joystick click to GND
  analogReadResolution(10);

  for (int i = 0; i < 256; i++)            // whine oscillator's sine table
    SINE_Q13[i] = (int16_t)lroundf(8192.0f * sinf(i * 6.2831853f / 256.0f));

  analogWriteResolution(12);
  analogWrite(A0, 2048);                   // configures the DAC; ISR pokes DADR

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

#if ENABLE_LCD
  lcd.begin(16, 2);
  lcd.print("   REVALERT");
  lcd.setCursor(0, 1);
  lcd.print("  blackwing v8");
#endif

  matrix.begin();
  imuOk = imuInit();

  if (!startAudio()) {
    Serial.println("no free timer for audio - halting");
    while (true) {}
  }
  Serial.println(imuOk ? "revalert: IMU ok, riding"
                       : "revalert: no IMU yet - limp mode, self-healing");
}

void loop() {
  static uint32_t last = 0, tick = 0;
  uint32_t now = millis();
  if (now - last < CTL_MS) return;
  last = now;
  tick++;
  const float dt = CTL_MS / 1000.0f;

  // ---- motion -> speed, with a self-healing sensor
  // Losing the IMU mid-ride (loose header + vibration) must not kill the
  // device: detect it fast, keep alerting in limp mode, keep trying to heal.
  float mag;
  if (imuOk && imuRead(mag)) {
    imuFails = 0;
  } else {
    if (imuOk && ++imuFails >= 25) {       // ~0.25 s of bad reads = it's gone
      imuOk = false;
      Serial.println("imu LOST - limp mode, self-healing...");
    }
    mag = grav;                            // hold baseline: buzz reads zero
  }
  if (!imuOk && now - imuLastRetry > 1000) {   // heal attempt, once a second
    imuLastRetry = now;
    i2cBusClear();                         // unstick the bus if it's wedged
    if (imuInit()) {
      imuOk = true;
      imuFails = 0;
      imuRecoveries++;
      float m;
      if (imuRead(m)) grav = m;            // re-seat baseline: no phantom rev
      Serial.print("imu RECOVERED (#");
      Serial.print(imuRecoveries);
      Serial.println(")");
    }
  }
  grav += (mag - grav) * GRAV_TRACK;       // slow baseline (gravity + tilt)
  float buzz = fabsf(mag - grav) - DEADBAND;   // vibration + accel events, in g
  if (buzz < 0.0f) buzz = 0.0f;            // ...minus the sensor's own noise
  energy += (buzz - energy) * ENV_TRACK;
  speedI += (SPEED_IN * energy - SPEED_LEAK * speedI) * dt;
  if (speedI < 0.0f) speedI = 0.0f;

  // ---- joystick: up/down = volume, left/right = sensitivity (the
  // calibration dial); spring-centered so both are nudge-to-change. The
  // dominant axis wins, which makes sloppy diagonal thumbing safe.
  static float volSet = VOL_DEFAULT, sensFull = SPEED_FULL;
  static uint32_t sensShowUntil = 0;
  int y1 = analogRead(PIN_JOY_Y), y2 = analogRead(PIN_JOY_Y),
      y3 = analogRead(PIN_JOY_Y);
  int x1 = analogRead(PIN_JOY_X), x2 = analogRead(PIN_JOY_X),
      x3 = analogRead(PIN_JOY_X);
  int yraw = max(min(y1, y2), min(max(y1, y2), y3));
  int xraw = max(min(x1, x2), min(max(x1, x2), x3));
  float dy = (yraw - 512) / 512.0f;
  float dx = (xraw - 512) / 512.0f;
  if (fabsf(dy) < JOY_DEAD) dy = 0.0f;
  if (fabsf(dx) < JOY_DEAD) dx = 0.0f;
  if (fabsf(dy) >= fabsf(dx)) dx = 0.0f; else dy = 0.0f;
  if (dy != 0.0f) {                        // up/down: volume
    volSet += JOY_DIR * dy * VOL_RATE * dt;
    if (volSet < 0.0f) volSet = 0.0f;
    if (volSet > MAX_GAIN) volSet = MAX_GAIN;
  }
  if (dx != 0.0f) {                        // left/right: sensitivity value
    sensFull -= SENS_DIR * dx * SENS_RATE * dt;
    if (sensFull < SENS_MIN) sensFull = SENS_MIN;
    sensShowUntil = now + 1500;            // no ceiling, on purpose
  }

  // ---- speed -> rpm (idle floor always on: that's the pedestrian alert)
  float t = speedI / sensFull;
  if (t > 1.0f) t = 1.0f;
  t = powf(t, RPM_CURVE);
  float target = IDLE_RPM + (REDLINE - IDLE_RPM) * t;

  // ---- pedestrian sensor: someone ahead while moving -> rev at them
  // (double-click the joystick to toggle it when it gets annoying)
  static uint32_t lastNear = (uint32_t)-100000;   // "long ago", no boot alert
  static float prox = 0.0f, lastCm = 9999.0f;
  static bool sonarOn = true;
#if ENABLE_SONAR
  if (sonarOn && tick % 10 == 0) {         // ping at 10 Hz
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    unsigned long us = pulseIn(PIN_ECHO, HIGH, 8000);   // ~1.3 m max wait
    lastCm = us ? us / 58.0f : 9999.0f;    // timeout/no sensor = far away
    // moving = armed; with no IMU we can't tell, so stay armed (limp mode
    // keeps the safety function alive - mute if it bothers people parked)
    if (lastCm < PROX_CM && (speedI > 0.15f || !imuOk)) lastNear = now;
  }
#endif
  float proxT = (now - lastNear < PROX_HOLD_MS) ? 1.0f : 0.0f;
  prox += (proxT - prox) * 0.15f;
  float floorRpm = IDLE_RPM + (PROX_REV - IDLE_RPM) * prox;
  if (target < floorRpm) target = floorRpm;

  // ---- joystick click: single = rev blip (fires instantly - a horn can't
  // lag), double within DBL_MS = pedestrian auto-alert on/off (the second
  // click cancels the first click's blip so the toggle reads clean)
  static bool swWas = HIGH;
  static uint32_t swLastPress = 0, blipUntil = 0, pedShowUntil = 0;
  bool swNow = digitalRead(PIN_JOY_SW);
  if (swWas == HIGH && swNow == LOW && now - swLastPress > 60) {
    if (now - swLastPress < DBL_MS) {      // double: toggle the ped alert
      sonarOn = !sonarOn;
      blipUntil = now;                     // kill the first click's blip
      lastNear = now - PROX_HOLD_MS;       // and any active alert ends now
      lastCm = 9999.0f;
      pedShowUntil = now + 1500;
      Serial.println(sonarOn ? "ped alert ON" : "ped alert OFF");
    } else {                               // single: the "excuse me" horn
      blipUntil = now + BLIP_MS;
    }
    swLastPress = now;
  }
  swWas = swNow;
  if (now < blipUntil && target < BLIP_RPM) target = BLIP_RPM;

  curRpm += (target - curRpm) * 0.22f;     // the desktop glide feel

  // ---- alive: slight rpm wobble + uneven bangs (synth.py sec 6.4)
  wob = 0.95f * wob + 0.087f * frand();
  aj  = 0.85f * aj  + 0.26f  * frand();

  // ---- volume: the joystick block above owns volSet (no mute control -
  // hold the stick down a moment and volume rides to zero instead)
  float gTarget = volSet;
  if (tick < 100) gTarget *= tick / 100.0f;  // 1 s fade-in, no power-on pop
  float gStep = gTarget - gain;
  if (gStep > 0.08f) gStep = 0.08f;          // up: full scale in ~0.75 s
  if (gStep < -0.30f) gStep = -0.30f;        // down faster so mute stays snappy
  gain += gStep;

  // ---- rev light: green -> red with revs; white strobe on pedestrian alert
  // (analogWriteResolution(12) is global, so PWM is 0..4095 here too)
#if ENABLE_RGB
  float rr = t, gg = 1.0f - t, bb = 0.0f;
  if (!imuOk) {                            // limp mode: slow amber blink
    bool on = (tick >> 5) & 1;
    rr = on ? 1.0f : 0.0f;
    gg = on ? 0.35f : 0.0f;
    bb = 0.0f;
  }
  if (prox > 0.5f && ((tick >> 3) & 1)) rr = gg = bb = 1.0f;
  analogWrite(PIN_RGB_R, (int)(rr * 4095.0f));
  analogWrite(PIN_RGB_G, (int)(gg * 4095.0f));
  analogWrite(PIN_RGB_B, (int)(bb * 4095.0f));
#endif

  // ---- hand the ISR its new recipe
  float rpm = curRpm * (1.0f + 0.02f * wob);
  uint32_t step = (uint32_t)(rpm / 120.0f / SR_AUDIO * 4294967296.0f);
  uint8_t j = 0;
  while (j < WT_COUNT - 2 && rpm > WT_RPMS[j + 1]) j++;
  float w = (rpm - WT_RPMS[j]) / (float)(WT_RPMS[j + 1] - WT_RPMS[j]);
  if (w < 0.0f) w = 0.0f;
  if (w > 1.0f) w = 1.0f;
  float nz = WT_NOISE_Q13[j] * (1.0f - w) + WT_NOISE_Q13[j + 1] * w;
  int32_t g_q8 = (int32_t)(gain * (1.0f + 0.3f * aj) * 256.0f);
  if (g_q8 < 0) g_q8 = 0;

  // supercharger whine recipe: pitch tracks rpm; level fades in across
  // WHINE_FROM..WHINE_FULL and rides the same master gain/mute as the engine
#if ENABLE_WHINE
  float wl = (curRpm - WHINE_FROM) / (WHINE_FULL - WHINE_FROM);
  if (wl < 0.0f) wl = 0.0f;
  if (wl > 1.0f) wl = 1.0f;
#else
  const float wl = 0.0f;
#endif
  uint32_t wstep = (uint32_t)((300.0f + rpm * 0.5f) / SR_AUDIO * 4294967296.0f);

  noInterrupts();
  ctl.step      = step;
  ctl.w_q15     = (int32_t)(w * 32767.0f);
  ctl.j         = j;
  ctl.noise_q13 = (int32_t)nz;
  ctl.gain_q8   = g_q8;
  ctl.wstep     = wstep;
  ctl.whine_q15 = (int32_t)(wl * WHINE_MAX * 32767.0f);
  interrupts();

  // ---- rev bar at 20 fps, LCD + serial at 5 Hz (offset so they don't stack)
  if (tick % 5 == 0) drawRevBar(t);
#if ENABLE_LCD
  if (tick % 20 == 10) {
    char line[17];
    int g10 = (int)(gain * 10.0f);
    snprintf(line, sizeof line, "RPM %4d    V%d.%d", (int)curRpm,
             g10 / 10, g10 % 10);
    lcd.setCursor(0, 0);
    lcd.print(line);
    char sensbuf[9];
    const char *st;
    if (now < sensShowUntil) {             // stick just adjusted: show it
      int s10 = (int)(sensFull * 10.0f + 0.5f);
      snprintf(sensbuf, sizeof sensbuf, "SENS%d.%d", s10 / 10, s10 % 10);
      st = sensbuf;
    } else if (now < pedShowUntil) {       // just toggled the ped alert
      st = sonarOn ? "PED ON " : "PED OFF";
    } else {
      st = prox > 0.5f  ? "PED!REV"
         : !imuOk       ? "NO IMU!"
         : t > 0.9f     ? "REDLINE"
         : t > 0.25f    ? "RIDING "
         :                "IDLE   ";
    }
    if (sonarOn) {
      int cm = (int)(lastCm > 9999.0f ? 9999.0f : lastCm);
      snprintf(line, sizeof line, "%-8s%6dcm", st, cm);
    } else {
      snprintf(line, sizeof line, "%-8s%8s", st, "ped:off");
    }
    lcd.setCursor(0, 1);
    lcd.print(line);
  }
#endif
  if (tick % 20 == 0) {
    Serial.print("rpm ");     Serial.print((int)curRpm);
    Serial.print("  speed "); Serial.print(speedI, 2);
    Serial.print("  buzz ");  Serial.print(energy, 3);
    Serial.print("  gain ");  Serial.print(gain, 1);
    Serial.print("  joyY ");  Serial.print(yraw);
    Serial.print("  joyX ");  Serial.print(xraw);
    Serial.print("  sens ");  Serial.print(sensFull, 1);
    if (!imuOk) Serial.print("  [imu LOST]");
    else if (imuRecoveries) {
      Serial.print("  heals:");
      Serial.print(imuRecoveries);
    }
    Serial.println(sonarOn ? "" : "  [ped off]");
  }
}
