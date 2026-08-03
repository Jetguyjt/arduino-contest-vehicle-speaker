/*
  RevAlert v4 - motion-driven Blackwing V8 for the Arduino UNO R4 WiFi.

  v4 = the ergonomic-controls version: a joystick (volume nudge + click-mute)
  and a KY-040 rotary encoder (sensitivity clicks + push = rev blip) replace
  the v3 pot + button, because they tape to the OUTSIDE of the box better.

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
    joystick   -> +5V, GND, VRy -> A1, SW -> D2   (VRx unused: "2 sides dead";
                  spring-centered, so deflect = volume ramps, release = holds,
                  click = mute. v3 pot+button fallback: set VOL_INPUT 1)
    encoder    -> KY-040: + -> 5V, GND, CLK -> D0, DT -> D1, SW -> A3
                  (clicks = sensitivity, push = manual rev blip / "horn")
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

// ---- bench kill-switches: set any to 0 to rule that subsystem out fast
#define ENABLE_LCD    1
#define ENABLE_WHINE  1
#define ENABLE_SONAR  1
#define ENABLE_RGB    1

// ---- volume source: 0 = fixed VOL_DEFAULT, 1 = pot on A1, 2 = joystick
#define VOL_INPUT     2

// ---------------------------------------------------------------- tuning
// The sound
static const float SR_AUDIO   = 22050.0f;  // audio ISR rate
static const float IDLE_RPM   = 600.0f;    // measured Blackwing idle (40 Hz firing)
static const float REDLINE    = 6500.0f;
static const float MAX_GAIN   = 6.0f;      // full volume = drive hard into tanh
static const float VOL_DEFAULT= 3.0f;      // boot volume (joystick/fixed modes)
static const float VOL_RATE   = 3.0f;      // gain change per second, full stick
static const float JOY_DIR    = 1.0f;      // -1 if up/down feels flipped
static const float JOY_DEAD   = 0.18f;     // stick deadzone (spring-center slop)

// Motion feel - tuned in src/sim_motion.py first, then copied here.
// accel magnitude (g) -> high-passed "buzz" -> fast envelope -> leaky speed
static const float GRAV_TRACK = 0.01f;     // gravity baseline tracker, per 10 ms
static const float ENV_TRACK  = 0.30f;     // buzz envelope smoothing, per 10 ms
static const float DEADBAND   = 0.010f;    // g ignored (IMU noise ~4 mg rms)
static const float SPEED_IN   = 21.0f;     // how fast buzz builds "speed", 1/s
static const float SPEED_LEAK = 1.5f;      // bleed-off: idle ~1.5 s after stopping
static const float SPEED_FULL = 2.0f;      // redline speed at boot (the
                                           // encoder adjusts it live)
static const float SENS_MIN   = 0.8f;      // encoder range: hair trigger...
static const float SENS_MAX   = 4.0f;      // ...to needs-hard-riding
static const float SENS_STEP  = 0.1f;      // per encoder detent
static const float BLIP_RPM   = 4500.0f;   // manual rev blip (encoder push)
static const uint32_t BLIP_MS = 1200;
static const float RPM_CURVE  = 0.7f;      // <1 lifts the midrange response

static const uint32_t CTL_MS  = 10;        // 100 Hz control loop

// The extras
static const float PROX_CM    = 50.0f;    // pedestrian alert distance
static const float PROX_REV   = 3400.0f;   // rpm floor while warning someone
static const uint32_t PROX_HOLD_MS = 1500; // keep warning after they clear
static const float WHINE_FROM = 1600.0f;   // supercharger whine fades in here

// Pins (D2 button and A0/A1 defined by use above)
static const int PIN_RGB_R = 3, PIN_BUZZ = 8, PIN_RGB_G = 9, PIN_RGB_B = 10;
static const int PIN_TRIG = 13, PIN_ECHO = A2;
static const int PIN_JOY_Y = A1, PIN_JOY_SW = 2;   // v3 pot/button's old pins
static const int PIN_ENC_CLK = 0, PIN_ENC_DT = 1, PIN_ENC_SW = A3;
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

// ---- rotary encoder, sampled from the audio ISR (~689 Hz - the 100 Hz loop
// would drop clicks on a fast spin). Quadrature state table: each valid
// transition counts a quarter-detent, invalid transitions count zero, so
// contact bounce cancels itself. The main loop consumes whole detents.
static const int8_t ENC_QTAB[16] = { 0, -1,  1,  0,
                                     1,  0,  0, -1,
                                    -1,  0,  0,  1,
                                     0,  1, -1,  0};
static volatile int32_t encQuarters = 0;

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

  // encoder sampling piggybacks here, every 32nd sample
  static uint8_t encPrev = 3, encDiv = 0;
  if ((++encDiv & 31) == 0) {
    uint8_t cur = (digitalRead(PIN_ENC_CLK) << 1) | digitalRead(PIN_ENC_DT);
    encQuarters += ENC_QTAB[(encPrev << 2) | cur];
    encPrev = cur;
  }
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

// ------------------------------------------------- supercharger whine timer
// The tone() library heap-allocates and tears its timer down on every pitch
// change (stepped, piano-like sweeps). The whine drives its own FspTimer
// instead: the ISR just toggles the buzzer pin, and a pitch change is one
// buffered period-register write that lands at the next cycle boundary -
// continuous, glitch-free sweeps at the full 100 Hz control rate.
static FspTimer whineTimer;
static bool whineOk = false, whineRunning = false;
static uint32_t whineClk = 0;              // timer clock after divider, Hz

static void whineISR(timer_callback_args_t *) {
  static bool s = false;
  s = !s;
  digitalWrite(PIN_BUZZ, s ? HIGH : LOW);
}

static bool startWhineTimer() {
  uint8_t type = GPT_TIMER;
  int8_t ch = FspTimer::get_available_timer(type);
  if (ch < 0) return false;                // no free timer: just no whine
  if (!whineTimer.begin(TIMER_MODE_PERIODIC, type, (uint8_t)ch,
                        2000.0f, 0.0f, whineISR, nullptr)) return false;
  if (!whineTimer.setup_overflow_irq()) return false;
  if (!whineTimer.open()) return false;
  whineTimer.stop();                       // silent until the revs call for it
  whineClk = whineTimer.get_freq_hz();
  return whineClk != 0;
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
  pinMode(PIN_JOY_SW, INPUT_PULLUP);       // mute: joystick click to GND
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);      // KY-040 has pullups too - fine
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);       // rev blip
  analogReadResolution(10);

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
  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);
#if ENABLE_WHINE
  whineOk = startWhineTimer();             // after audio, so audio picks first
  if (!whineOk) Serial.println("no free timer for the whine - exhaust only");
#endif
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

  // ---- encoder -> sensitivity: how hard you must ride to reach redline.
  // Different vehicles buzz differently; this is the calibration dial.
  static float sensFull = SPEED_FULL;
  static uint32_t sensShowUntil = 0;
  noInterrupts();
  int32_t q = encQuarters;
  int32_t detents = q / 4;                 // whole clicks only
  encQuarters = q - detents * 4;           // keep the fraction for next tick
  interrupts();
  if (detents != 0) {
    sensFull -= detents * SENS_STEP;       // clockwise = revs come easier
    if (sensFull < SENS_MIN) sensFull = SENS_MIN;
    if (sensFull > SENS_MAX) sensFull = SENS_MAX;
    sensShowUntil = now + 1500;
  }

  // ---- speed -> rpm (idle floor always on: that's the pedestrian alert)
  float t = speedI / sensFull;
  if (t > 1.0f) t = 1.0f;
  t = powf(t, RPM_CURVE);
  float target = IDLE_RPM + (REDLINE - IDLE_RPM) * t;

  // ---- pedestrian sensor: someone ahead while moving -> rev at them
  static uint32_t lastNear = (uint32_t)-100000;   // "long ago", no boot alert
  static float prox = 0.0f, lastCm = 9999.0f;
#if ENABLE_SONAR
  if (tick % 10 == 0) {                    // ping at 10 Hz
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

  // ---- manual rev blip (encoder push): the "excuse me" horn - works
  // parked too, no sonar needed
  static bool encWas = HIGH;
  static uint32_t encLastEdge = 0, blipUntil = 0;
  bool encNow = digitalRead(PIN_ENC_SW);
  if (encWas == HIGH && encNow == LOW && now - encLastEdge > 50) {
    blipUntil = now + BLIP_MS;
    encLastEdge = now;
  }
  encWas = encNow;
  if (now < blipUntil && target < BLIP_RPM) target = BLIP_RPM;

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
  // ---- volume (median-of-3 reads + the slew limit below keep any wiring
  // noise from pumping the volume at audible rates)
#if VOL_INPUT == 2
  // joystick: spring-centered, so volume is nudge-to-change - deflect to
  // ramp (speed follows deflection), release to hold where you left it
  static float volSet = VOL_DEFAULT;
  int p1 = analogRead(PIN_JOY_Y), p2 = analogRead(PIN_JOY_Y),
      p3 = analogRead(PIN_JOY_Y);
  int praw = max(min(p1, p2), min(max(p1, p2), p3));
  float defl = (praw - 512) / 512.0f;
  if (fabsf(defl) > JOY_DEAD) {
    volSet += JOY_DIR * defl * VOL_RATE * dt;
    if (volSet < 0.0f) volSet = 0.0f;
    if (volSet > MAX_GAIN) volSet = MAX_GAIN;
  }
  float gTarget = muted ? 0.0f : volSet;
#elif VOL_INPUT == 1
  // pot on A1, absolute - the v3 way
  int p1 = analogRead(A1), p2 = analogRead(A1), p3 = analogRead(A1);
  int praw = max(min(p1, p2), min(max(p1, p2), p3));
  float gTarget = muted ? 0.0f : MAX_GAIN * (praw / 1023.0f);
#else
  int praw = 0;                            // no control: fixed volume
  float gTarget = muted ? 0.0f : VOL_DEFAULT;
#endif
  if (tick < 100) gTarget *= tick / 100.0f;  // 1 s fade-in, no power-on pop
  float gStep = gTarget - gain;
  if (gStep > 0.08f) gStep = 0.08f;          // up: full scale in ~0.75 s
  if (gStep < -0.30f) gStep = -0.30f;        // down faster so mute stays snappy
  gain += gStep;

  // ---- supercharger whine on the piezo (the real car IS supercharged)
  // hysteresis decides on/off; pitch retunes every tick via one buffered
  // register write on our own timer - a continuous sweep, no steps
  static bool whineOn = false;
#if ENABLE_WHINE
  if (whineOn) {
    if (muted || gain < 0.25f || curRpm < WHINE_FROM - 150.0f) whineOn = false;
  } else {
    if (!muted && gain > 0.5f && curRpm > WHINE_FROM) whineOn = true;
  }
  if (whineOk) {
    if (whineOn) {
      uint32_t toggleHz = (uint32_t)(2.0f * (300.0f + curRpm * 0.5f));
      whineTimer.set_period(whineClk / toggleHz);   // smooth, lands next cycle
      if (!whineRunning) { whineTimer.start(); whineRunning = true; }
    } else if (whineRunning) {
      whineTimer.stop();
      digitalWrite(PIN_BUZZ, LOW);
      whineRunning = false;
    }
  }
#endif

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

  noInterrupts();
  ctl.step      = step;
  ctl.w_q15     = (int32_t)(w * 32767.0f);
  ctl.j         = j;
  ctl.noise_q13 = (int32_t)nz;
  ctl.gain_q8   = g_q8;
  interrupts();

  // ---- rev bar at 20 fps, LCD + serial at 5 Hz (offset so they don't stack)
  if (tick % 5 == 0) drawRevBar(t, muted);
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
    if (now < sensShowUntil) {             // encoder just clicked: show it
      int s10 = (int)(sensFull * 10.0f + 0.5f);
      snprintf(sensbuf, sizeof sensbuf, "SENS%d.%d", s10 / 10, s10 % 10);
      st = sensbuf;
    } else {
      st = muted        ? "MUTED  "
         : prox > 0.5f  ? "PED!REV"
         : !imuOk       ? "NO IMU!"
         : t > 0.9f     ? "REDLINE"
         : t > 0.25f    ? "RIDING "
         :                "IDLE   ";
    }
    int cm = (int)(lastCm > 9999.0f ? 9999.0f : lastCm);
    snprintf(line, sizeof line, "%-8s%6dcm", st, cm);
    lcd.setCursor(0, 1);
    lcd.print(line);
  }
#endif
  if (tick % 20 == 0) {
    Serial.print("rpm ");     Serial.print((int)curRpm);
    Serial.print("  speed "); Serial.print(speedI, 2);
    Serial.print("  buzz ");  Serial.print(energy, 3);
    Serial.print("  gain ");  Serial.print(gain, 1);
    Serial.print("  a1 ");    Serial.print(praw);
    Serial.print("  sens ");  Serial.print(sensFull, 1);
    if (!imuOk) Serial.print("  [imu LOST]");
    else if (imuRecoveries) {
      Serial.print("  heals:");
      Serial.print(imuRecoveries);
    }
    Serial.println(muted ? "  [muted]" : "");
  }
}
