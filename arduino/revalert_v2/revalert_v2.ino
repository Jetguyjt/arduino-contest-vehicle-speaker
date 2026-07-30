/*
  RevAlert - motion-driven Blackwing V8 for the Arduino UNO R4 WiFi.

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
    MPU-6050   -> VCC 3V3, GND, SDA -> SDA, SCL -> SCL
    volume pot -> wiper A1, ends 5V/GND         (optional: floats to ~mid)
    mute button-> D2 to GND (internal pullup)   (optional)
    LCD1602    -> RS D12, E D11, LCD D4..D7 -> D7 D6 D5 D4; VSS/RW/K -> GND,
                  VDD -> 5V, A -> 5V via 220R, V0 -> contrast pot wiper
    buzzer     -> + D8, - GND  (PASSIVE buzzer: the supercharger whine)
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

// ---------------------------------------------------------------- tuning
// The sound
static const float SR_AUDIO   = 22050.0f;  // audio ISR rate
static const float IDLE_RPM   = 600.0f;    // measured Blackwing idle (40 Hz firing)
static const float REDLINE    = 6500.0f;
static const float MAX_GAIN   = 6.0f;      // pot full = drive hard into tanh

// Motion feel - tuned in src/sim_motion.py first, then copied here.
// accel magnitude (g) -> high-passed "buzz" -> fast envelope -> leaky speed
static const float GRAV_TRACK = 0.01f;     // gravity baseline tracker, per 10 ms
static const float ENV_TRACK  = 0.30f;     // buzz envelope smoothing, per 10 ms
static const float DEADBAND   = 0.010f;    // g ignored (IMU noise ~4 mg rms)
static const float SPEED_IN   = 21.0f;     // how fast buzz builds "speed", 1/s
static const float SPEED_LEAK = 1.5f;      // bleed-off: idle ~1.5 s after stopping
static const float SPEED_FULL = 2.0f;      // speed value that means redline
static const float RPM_CURVE  = 0.7f;      // <1 lifts the midrange response

static const uint32_t CTL_MS  = 10;        // 100 Hz control loop

// The extras
static const float PROX_CM    = 120.0f;    // pedestrian alert distance
static const float PROX_REV   = 3400.0f;   // rpm floor while warning someone
static const uint32_t PROX_HOLD_MS = 1500; // keep warning after they clear
static const float WHINE_FROM = 1600.0f;   // supercharger whine fades in here

// Pins (D2 button and A0/A1 defined by use above)
static const int PIN_RGB_R = 3, PIN_BUZZ = 8, PIN_RGB_G = 9, PIN_RGB_B = 10;
static const int PIN_TRIG = 13, PIN_ECHO = A2;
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
};
static volatile Ctl ctl = {0, 0, 0, 0, 0};

static FspTimer audioTimer;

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

  int32_t sig = ((tonal + noise) * ctl.gain_q8) >> 8;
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

static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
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
// box is mounted, so (mag - slow baseline) is pure motion.
static float imuAccelMag() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return 1.0f;
  Wire.requestFrom(MPU_ADDR, (uint8_t)6);
  if (Wire.available() < 6) return 1.0f;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float x = ax / 8192.0f, y = ay / 8192.0f, z = az / 8192.0f;
  return sqrtf(x * x + y * y + z * z);
}

// ------------------------------------------------------------ LED matrix
static ArduinoLEDMatrix matrix;
static uint8_t grid[8][12];

static void drawRevBar(float t, bool muted) {
  static uint8_t flashPhase = 0;
  memset(grid, 0, sizeof(grid));
  if (muted) {                             // just a dim corner dot
    grid[7][0] = 1;
  } else if (t > 0.95f && ((++flashPhase >> 1) & 1)) {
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
static bool muted = false;
static uint32_t ctlLcg = 12345;

static float frand() {                     // uniform -1..1, cheap
  ctlLcg = 1664525u * ctlLcg + 1013904223u;
  return (int32_t)ctlLcg / 2147483648.0f;
}

void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT_PULLUP);                // mute button to GND
  analogReadResolution(10);

  analogWriteResolution(12);
  analogWrite(A0, 2048);                   // configures the DAC; ISR pokes DADR

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

  lcd.begin(16, 2);
  lcd.print("   REVALERT");
  lcd.setCursor(0, 1);
  lcd.print("  blackwing v8");

  matrix.begin();
  imuOk = imuInit();

  if (!startAudio()) {
    Serial.println("no free timer for audio - halting");
    while (true) {}
  }
  Serial.println(imuOk ? "revalert: IMU ok, riding"
                       : "revalert: NO IMU - idle only");
}

void loop() {
  static uint32_t last = 0, tick = 0;
  uint32_t now = millis();
  if (now - last < CTL_MS) return;
  last = now;
  tick++;
  const float dt = CTL_MS / 1000.0f;

  // ---- motion -> speed
  float mag = imuOk ? imuAccelMag() : 1.0f;
  grav += (mag - grav) * GRAV_TRACK;       // slow baseline (gravity + tilt)
  float buzz = fabsf(mag - grav) - DEADBAND;   // vibration + accel events, in g
  if (buzz < 0.0f) buzz = 0.0f;            // ...minus the sensor's own noise
  energy += (buzz - energy) * ENV_TRACK;
  speedI += (SPEED_IN * energy - SPEED_LEAK * speedI) * dt;
  if (speedI < 0.0f) speedI = 0.0f;

  // ---- speed -> rpm (idle floor always on: that's the pedestrian alert)
  float t = speedI / SPEED_FULL;
  if (t > 1.0f) t = 1.0f;
  t = powf(t, RPM_CURVE);
  float target = IDLE_RPM + (REDLINE - IDLE_RPM) * t;

  // ---- pedestrian sensor: someone ahead while moving -> rev at them
  static uint32_t lastNear = (uint32_t)-100000;   // "long ago", no boot alert
  static float prox = 0.0f, lastCm = 9999.0f;
  if (tick % 10 == 0) {                    // ping at 10 Hz
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    unsigned long us = pulseIn(PIN_ECHO, HIGH, 8000);   // ~1.3 m max wait
    lastCm = us ? us / 58.0f : 9999.0f;    // timeout/no sensor = far away
    if (lastCm < PROX_CM && speedI > 0.15f) lastNear = now;
  }
  float proxT = (now - lastNear < PROX_HOLD_MS) ? 1.0f : 0.0f;
  prox += (proxT - prox) * 0.15f;
  float floorRpm = IDLE_RPM + (PROX_REV - IDLE_RPM) * prox;
  if (target < floorRpm) target = floorRpm;

  curRpm += (target - curRpm) * 0.22f;     // the desktop glide feel

  // ---- alive: slight rpm wobble + uneven bangs (synth.py sec 6.4)
  wob = 0.95f * wob + 0.087f * frand();
  aj  = 0.85f * aj  + 0.26f  * frand();

  // ---- controls
  static bool btnWas = HIGH;               // mute: toggle on press, not hold
  static uint32_t lastEdge = 0;
  bool btnNow = digitalRead(2);
  if (btnWas == HIGH && btnNow == LOW && now - lastEdge > 50) {
    muted = !muted;
    lastEdge = now;
  }
  btnWas = btnNow;
  float pot = analogRead(A1) / 1023.0f;
  float gTarget = muted ? 0.0f : MAX_GAIN * pot;
  if (tick < 100) gTarget *= tick / 100.0f;  // 1 s fade-in, no power-on pop
  gain += (gTarget - gain) * 0.25f;

  // ---- supercharger whine on the piezo (the real car IS supercharged)
  if (!muted && gain > 0.3f && curRpm > WHINE_FROM) {
    tone(PIN_BUZZ, (unsigned)(300.0f + curRpm * 0.5f));
  } else {
    noTone(PIN_BUZZ);
  }

  // ---- rev light: green -> red with revs; white strobe on pedestrian alert
  // (analogWriteResolution(12) is global, so PWM is 0..4095 here too)
  float rr = t, gg = 1.0f - t, bb = 0.0f;
  if (prox > 0.5f && ((tick >> 3) & 1)) rr = gg = bb = 1.0f;
  analogWrite(PIN_RGB_R, (int)(rr * 4095.0f));
  analogWrite(PIN_RGB_G, (int)(gg * 4095.0f));
  analogWrite(PIN_RGB_B, (int)(bb * 4095.0f));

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

  noInterrupts();
  ctl.step      = step;
  ctl.w_q15     = (int32_t)(w * 32767.0f);
  ctl.j         = j;
  ctl.noise_q13 = (int32_t)nz;
  ctl.gain_q8   = g_q8;
  interrupts();

  // ---- rev bar at 20 fps, LCD + serial at 5 Hz (offset so they don't stack)
  if (tick % 5 == 0) drawRevBar(t, muted);
  if (tick % 20 == 10) {
    char line[17];
    int g10 = (int)(gain * 10.0f);
    snprintf(line, sizeof line, "RPM %4d    V%d.%d", (int)curRpm,
             g10 / 10, g10 % 10);
    lcd.setCursor(0, 0);
    lcd.print(line);
    const char *st = muted        ? "MUTED  "
                   : prox > 0.5f  ? "PED!REV"
                   : t > 0.9f     ? "REDLINE"
                   : t > 0.25f    ? "RIDING "
                   :                "IDLE   ";
    int cm = (int)(lastCm > 9999.0f ? 9999.0f : lastCm);
    snprintf(line, sizeof line, "%-8s%6dcm", st, cm);
    lcd.setCursor(0, 1);
    lcd.print(line);
  }
  if (tick % 20 == 0) {
    Serial.print("rpm ");     Serial.print((int)curRpm);
    Serial.print("  speed "); Serial.print(speedI, 2);
    Serial.print("  buzz ");  Serial.print(energy, 3);
    Serial.print("  gain ");  Serial.print(gain, 1);
    Serial.println(muted ? "  [muted]" : "");
  }
}
