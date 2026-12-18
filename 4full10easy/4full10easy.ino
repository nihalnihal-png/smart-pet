/*
  FULL PROTOTYPE v2: 3 touch pads + servo + buzzer + MPU6050 accelerometer
  Stroke detection + rocking / shake / drop detection + agitation/calming states
  + "lub-dub" heartbeat output.

  Pads   : LEFT OUT->GPIO25 | MIDDLE OUT->GPIO27 | RIGHT OUT->GPIO23
           (pad VCC -> 3V3, GND -> GND)
  Servo  : signal -> GPIO18 | red -> 5V/VIN | brown -> GND
  Buzzer : + -> GPIO26 | - -> GND   (active buzzer)
  MPU6050: VCC -> 3V3 | GND -> GND | SDA -> GPIO21 | SCL -> GPIO22
           AD0 -> GND (address 0x68) | INT -> GPIO32 (optional, unused here)
           XDA, XCL -> not connected
  Library: ESP32Servo. The MPU6050 is read directly over I2C (Wire), so no
           extra IMU library is needed.

  STATES    AGITATED -> SETTLING -> CALM -> SLEEP

  CALMING   gentle stroke   : comfort +GENTLE_GAIN
            holding a pad   : comfort +HOLD_GAIN per second
            ROCKING         : comfort +ROCK_GAIN per second  (new)
  AGITATING fast swipe      : comfort -FAST_PENALTY
            poking one pad  : straight back to AGITATED
            SHAKE           : comfort -SHAKE_PENALTY, violent shake -> AGITATED (new)
            DROP            : free-fall then impact -> AGITATED (new)
            no touch/motion : comfort drains slowly (AGITATED/SETTLING)

  ROCKING = repeated back-and-forth motion along the SAME axis (X, Y or Z),
  gentle in size, at roughly 0.3 - 4 Hz. Each axis is watched separately, so
  rocking in any direction counts. Gravity is removed first, so tilting
  back and forth (cradling) counts as well as moving the whole toy.
*/
#include <ESP32Servo.h>
#include <Wire.h>

// ---------------- PINS ----------------
const int PADS = 3;
const int PAD_PIN[PADS] = {25, 27, 23};
const char* PAD_NAME[PADS] = {"LEFT", "MIDDLE", "RIGHT"};
#define BUZZER_PIN 26
#define SERVO_PIN  18
#define LED_PIN    2
#define IMU_SDA    21
#define IMU_SCL    22

// ---------------- OUTPUT TUNING ----------------
const bool USE_BUZZER = true;          // false = servo only
const int  REST_DEG = 90;
const int  AMP_AGITATED = 35;          // thump size (deg) when agitated
const int  AMP_CALM     = 12;          // thump size when calm
const int  BPM_AGITATED = 120;
const int  BPM_CALM     = 60;

// ---------------- COMFORT / STATE TUNING ----------------
const float COMFORT_MAX      = 10.0f;
const float GENTLE_GAIN      = 2.0f;   // per gentle stroke
const float FAST_PENALTY     = 1.0f;   // per fast / rough stroke
const float HOLD_GAIN        = 0.8f;   // per second while a pad is held
const float DRAIN_PER_SEC    = 0.15f;  // when untouched for IDLE_DRAIN_MS
const unsigned long IDLE_DRAIN_MS = 4000;
const float TO_SETTLING = 2.0f;        // comfort needed to leave AGITATED
const float TO_CALM     = 7.0f;        // comfort needed for CALM
const float CALM_DROP   = 4.0f;        // CALM falls back to SETTLING below this
const unsigned long SLEEP_AFTER_MS = 30000;

const unsigned long DEBOUNCE_MS = 25;
const unsigned long MAX_STEP_MS = 700; // max gap between pads for a stroke
const unsigned long GENTLE_MS   = 200; // gap >= this = gentle, below = fast
const unsigned long POKE_MS     = 600; // same pad pressed again within this
const int POKES_TO_AGITATE      = 3;   // repeats (4 presses) = poking

// ---------------- IMU TUNING ----------------
const bool IMU_ENABLED      = true;    // false = ignore the accelerometer
const bool IMU_STREAM       = false;   // true = print dx,dy,dz at 100 Hz for Serial Plotter
const bool IMU_MASK_THUMP   = true;    // ignore IMU during the servo thump (see notes)
const unsigned long THUMP_MASK_MS = 280;
const uint8_t MPU_ADDR      = 0x68;
const unsigned long IMU_PERIOD_MS = 10;        // 100 Hz sampling
const float G_ALPHA         = 0.01f;           // gravity filter (smaller = slower)

// rocking
const float ROCK_ENTER_G    = 0.04f;   // swing must pass +/- this to count as a side
const float ROCK_MIN_PEAK   = 0.06f;   // each swing must reach at least this (g)
const float ROCK_MAX_PEAK   = 0.80f;   // bigger than this is not gentle rocking
const unsigned long ROCK_MIN_HALF_MS = 120;    // fastest swing (about 4 Hz)
const unsigned long ROCK_MAX_HALF_MS = 1500;   // slowest swing (about 0.3 Hz)
const unsigned long ROCK_HOLD_MS     = 1500;   // rocking stays "on" this long after last swing
const int   ROCK_SWINGS     = 4;       // swings in a row on one axis (= 2 full cycles)
const float ROCK_GAIN       = 0.8f;    // comfort per second while rocking

// shake
const float SHAKE_G         = 1.3f;    // dynamic acceleration that counts as a hit
const float SHAKE_VIOLENT_G = 2.5f;    // peak above this = violent shake
const unsigned long SHAKE_MIN_GAP_MS = 80;
const unsigned long SHAKE_WINDOW_MS  = 600;
const int   SHAKE_HITS      = 3;       // hits inside the window = shake
const float SHAKE_PENALTY   = 3.0f;

// drop
const float FREEFALL_G      = 0.35f;   // total acceleration below this = falling
const unsigned long FREEFALL_MIN_MS = 100;
const float IMPACT_G        = 1.8f;    // spike after falling
const unsigned long IMPACT_WINDOW_MS = 600;

// ---------------- STATE ----------------
enum State { AGITATED, SETTLING, CALM, SLEEP };
State state = AGITATED;
const char* NAMES[] = {"AGITATED", "SETTLING", "CALM", "SLEEP"};

Servo servo;
int servoDeg = -1;

bool padState[PADS] = {false, false, false};
bool padRaw[PADS]   = {false, false, false};
unsigned long padChangedAt[PADS] = {0, 0, 0};

int lastPad = -1;
unsigned long lastPadTime = 0;
int pokeCount = 0;
float comfort = 0;
unsigned long lastTouchMs = 0;         // last touch OR motion activity
unsigned long beatStart = 0;
bool thumpMasked = false;

// ---------------- IMU STATE ----------------
struct AxisRock {
  int8_t sign = 0;
  unsigned long lastFlip = 0;
  float peak = 0;
  uint8_t count = 0;
  unsigned long lastValid = 0;
};
AxisRock rockAx[3];
const char AXIS_NAME[3] = {'X', 'Y', 'Z'};

bool imuOk = false;
int imuFails = 0;
unsigned long lastImu = 0;
float gEst[3] = {0, 0, 0};
bool gInit = false;
float dyn[3] = {0, 0, 0};              // acceleration with gravity removed (g)
bool rocking = false;
int rockAxis = -1;

unsigned long shakeTimes[SHAKE_HITS] = {0};
int shakeIdx = 0;
unsigned long lastShakeHit = 0, lastShakeEvent = 0;
float shakePeak = 0;

bool inFreefall = false, ffArmed = false;
unsigned long freefallStart = 0, ffEnd = 0;

// ---------------- HELPERS ----------------
void moveServo(int deg) {
  if (deg == servoDeg) return;       // only send when target changes
  servoDeg = deg;
  servo.write(deg);
}

void buzz(bool on) {
  if (USE_BUZZER) digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
}

bool anyPadHeld() {
  for (int i = 0; i < PADS; i++) if (padState[i]) return true;
  return false;
}

float clampComfort(float c) {
  return c < 0 ? 0 : (c > COMFORT_MAX ? COMFORT_MAX : c);
}

void setState(State s) {
  if (s == state) return;
  state = s;
  beatStart = millis();
  if (s == AGITATED) comfort = 0;
  if (s == SETTLING && comfort < TO_SETTLING) comfort = TO_SETTLING;
  if (s == CALM) comfort = TO_CALM;
  Serial.printf(">> STATE: %s\n", NAMES[s]);
}

// ---------------- IMU: LOW LEVEL ----------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)MPU_ADDR, 1, (int)true) != 1) return -1;
  return Wire.read();
}

bool imuInit() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(50);

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;      // nothing answered at 0x68

  if (!mpuWrite(0x6B, 0x00)) return false;             // wake from sleep
  delay(100);
  mpuWrite(0x1A, 0x03);                                // low-pass filter about 44 Hz
  mpuWrite(0x1C, 0x10);                                // +/- 8 g range (4096 LSB per g)

  int id = mpuReadReg(0x75);
  Serial.printf("IMU found at 0x%02X, WHO_AM_I=0x%02X (0x68 is normal; clones may differ)\n",
                MPU_ADDR, id);
  return true;
}

bool imuRead(float a[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                                    // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6, (int)true) != 6) return false;
  for (int i = 0; i < 3; i++) {
    int hi = Wire.read();
    int lo = Wire.read();
    int16_t raw = (int16_t)((hi << 8) | lo);
    a[i] = raw / 4096.0f;                              // g
  }
  return true;
}

// ---------------- IMU: EVENTS ----------------
void onShake(unsigned long now, float peak) {
  lastTouchMs = now;
  bool violent = peak > SHAKE_VIOLENT_G;
  Serial.printf("  !! SHAKE (peak %.1f g)%s\n", peak, violent ? " - violent" : "");
  if (violent || state == SLEEP) {
    comfort = 0;
    setState(AGITATED);
  } else {
    comfort = clampComfort(comfort - SHAKE_PENALTY);
  }
}

void onDrop(unsigned long now) {
  lastTouchMs = now;
  Serial.println("  !! DROP detected -> agitated");
  comfort = 0;
  setState(AGITATED);
}

// ---------------- IMU: PROCESSING ----------------
void rockStep(int i, float d, unsigned long now) {
  AxisRock &ax = rockAx[i];
  int8_t newSign = 0;
  if (d > ROCK_ENTER_G) newSign = 1;
  else if (d < -ROCK_ENTER_G) newSign = -1;

  if (newSign != 0) {
    float mag = fabsf(d);
    if (ax.sign == 0) {                      // first swing on this axis
      ax.sign = newSign; ax.lastFlip = now; ax.peak = mag;
    } else if (newSign == ax.sign) {         // still on the same side
      if (mag > ax.peak) ax.peak = mag;
    } else {                                 // crossed to the other side = one swing done
      unsigned long half = now - ax.lastFlip;
      bool ok = half >= ROCK_MIN_HALF_MS && half <= ROCK_MAX_HALF_MS &&
                ax.peak >= ROCK_MIN_PEAK && ax.peak <= ROCK_MAX_PEAK;
      if (ok) { ax.count++; ax.lastValid = now; }
      else    { ax.count = 0; }
      ax.sign = newSign; ax.lastFlip = now; ax.peak = mag;
    }
  }
  if (now - ax.lastValid > ROCK_HOLD_MS) ax.count = 0;
}

void processImu(unsigned long now, float a[3]) {
  float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

  if (!gInit) {
    for (int i = 0; i < 3; i++) gEst[i] = a[i];
    gInit = true;
  }
  float dmag2 = 0;
  for (int i = 0; i < 3; i++) {
    gEst[i] += (a[i] - gEst[i]) * G_ALPHA;           // slow estimate of gravity
    dyn[i] = a[i] - gEst[i];                         // what is left is motion
    dmag2 += dyn[i] * dyn[i];
  }
  float dmag = sqrtf(dmag2);
  bool masked = IMU_MASK_THUMP && thumpMasked;

  // ---- drop: free-fall followed by an impact ----
  if (mag < FREEFALL_G) {
    if (!inFreefall) { inFreefall = true; freefallStart = now; }
    if (now - freefallStart >= FREEFALL_MIN_MS) { ffArmed = true; ffEnd = now; }
  } else {
    inFreefall = false;
  }
  if (ffArmed && mag > IMPACT_G && now - ffEnd <= IMPACT_WINDOW_MS) {
    ffArmed = false;
    onDrop(now);
  }
  if (ffArmed && now - ffEnd > IMPACT_WINDOW_MS) ffArmed = false;

  if (masked) return;                                // servo thump: skip shake and rocking

  // ---- shake: several strong hits close together ----
  if (dmag > SHAKE_G && now - lastShakeHit >= SHAKE_MIN_GAP_MS) {
    if (now - lastShakeHit > SHAKE_WINDOW_MS) shakePeak = 0;
    if (dmag > shakePeak) shakePeak = dmag;
    lastShakeHit = now;
    shakeTimes[shakeIdx] = now;
    shakeIdx = (shakeIdx + 1) % SHAKE_HITS;
    unsigned long oldest = shakeTimes[shakeIdx];     // oldest of the last SHAKE_HITS hits
    if (oldest != 0 && now - oldest <= SHAKE_WINDOW_MS && now - lastShakeEvent > 800) {
      lastShakeEvent = now;
      for (int i = 0; i < SHAKE_HITS; i++) shakeTimes[i] = 0;
      float peak = shakePeak;
      shakePeak = 0;
      onShake(now, peak);
    }
  }

  // ---- rocking: repeated swings along the same axis, any axis ----
  for (int i = 0; i < 3; i++) rockStep(i, dyn[i], now);

  int best = -1;
  uint8_t bestCount = 0;
  for (int i = 0; i < 3; i++) {
    if (rockAx[i].count >= ROCK_SWINGS && rockAx[i].count > bestCount) {
      best = i; bestCount = rockAx[i].count;
    }
  }
  bool nowRocking = best >= 0;
  if (nowRocking && !rocking)
    Serial.printf("  ~~ ROCKING started (axis %c)\n", AXIS_NAME[best]);
  if (!nowRocking && rocking)
    Serial.println("  ~~ rocking stopped");
  rocking = nowRocking;
  rockAxis = best;
}

void updateImu(unsigned long now) {
  if (!imuOk) return;
  if (now - lastImu < IMU_PERIOD_MS) return;
  lastImu = now;

  float a[3];
  if (!imuRead(a)) {
    if (++imuFails >= 50) {
      imuOk = false;
      rocking = false;
      Serial.println("IMU stopped responding - continuing with touch only");
    }
    return;
  }
  imuFails = 0;
  processImu(now, a);
  if (IMU_STREAM) Serial.printf("%.3f,%.3f,%.3f\n", dyn[0], dyn[1], dyn[2]);
}

// ---------------- PAD EVENTS ----------------
void onPadPressed(int p, unsigned long now) {
  lastTouchMs = now;
  Serial.printf("Pad %s pressed\n", PAD_NAME[p]);

  // poking: same pad pressed again and again
  if (p == lastPad && (now - lastPadTime) <= POKE_MS) pokeCount++;
  else pokeCount = 0;

  if (pokeCount >= POKES_TO_AGITATE) {
    pokeCount = 0;
    Serial.println("  !! Poking detected -> agitated");
    comfort = 0;
    setState(AGITATED);
    lastPad = p; lastPadTime = now;
    return;
  }

  // stroke: a different pad within MAX_STEP_MS
  if (lastPad >= 0 && lastPad != p && (now - lastPadTime) <= MAX_STEP_MS) {
    unsigned long gap = now - lastPadTime;
    bool gentle = gap >= GENTLE_MS;
    comfort = clampComfort(comfort + (gentle ? GENTLE_GAIN : -FAST_PENALTY));
    Serial.printf("  >>> STROKE %s -> %s (%s, %lu ms)  comfort=%.1f\n",
                  PAD_NAME[lastPad], PAD_NAME[p],
                  gentle ? "GENTLE" : "FAST", gap, comfort);
  }
  lastPad = p;
  lastPadTime = now;
}

void readPads(unsigned long now) {
  for (int i = 0; i < PADS; i++) {
    bool raw = digitalRead(PAD_PIN[i]) == HIGH;
    if (raw != padRaw[i]) { padRaw[i] = raw; padChangedAt[i] = now; }
    if ((now - padChangedAt[i]) >= DEBOUNCE_MS && raw != padState[i]) {
      padState[i] = raw;
      if (raw) onPadPressed(i, now);
    }
  }
}

// ---------------- STATE MACHINE ----------------
void updateState(unsigned long now, float dt) {
  bool held = anyPadHeld();
  if (held || rocking) lastTouchMs = now;            // rocking keeps the toy awake too

  if (state != SLEEP && state != CALM) {
    float gain = 0;
    if (held)    gain += HOLD_GAIN;
    if (rocking) gain += ROCK_GAIN;
    if (gain > 0) comfort = clampComfort(comfort + gain * dt);
    else if (now - lastTouchMs > IDLE_DRAIN_MS)
      comfort = clampComfort(comfort - DRAIN_PER_SEC * dt);
  }

  switch (state) {
    case AGITATED:
      if (comfort >= TO_SETTLING) setState(SETTLING);
      break;
    case SETTLING:
      if (comfort >= TO_CALM)      setState(CALM);
      else if (comfort <= 0)       setState(AGITATED);
      break;
    case CALM:
      if (comfort < CALM_DROP)     setState(SETTLING);
      else if (now - lastTouchMs > SLEEP_AFTER_MS) setState(SLEEP);
      break;
    case SLEEP:
      if (held || rocking || (now - lastTouchMs) < 200) {
        comfort = TO_SETTLING;
        setState(SETTLING);
      }
      break;
  }
}

// ---------------- HEARTBEAT OUTPUT ----------------
float calmness() {                    // 0 = agitated ... 1 = calm
  if (state == AGITATED) return 0;
  if (state == CALM) return 1;
  float p = (comfort - TO_SETTLING) / (TO_CALM - TO_SETTLING);
  return p < 0 ? 0 : (p > 1 ? 1 : p);
}

void updateOutputs(unsigned long now) {
  if (state == SLEEP) {
    buzz(false);
    digitalWrite(LED_PIN, LOW);
    moveServo(REST_DEG);
    thumpMasked = false;
    return;
  }

  float c = calmness();
  int bpm = BPM_AGITATED + (int)((BPM_CALM - BPM_AGITATED) * c);
  int amp = AMP_AGITATED + (int)((AMP_CALM - AMP_AGITATED) * c);
  unsigned long period = 60000UL / bpm;

  if (now - beatStart >= period) beatStart += period;
  unsigned long ph = now - beatStart;
  thumpMasked = ph < THUMP_MASK_MS;                  // IMU ignores the thump window

  // lub (0-100 ms), short gap, dub (160-260 ms)
  bool lub = ph < 100;
  bool dub = ph >= 160 && ph < 260;
  bool on  = lub || dub;

  moveServo(lub ? REST_DEG + amp : (dub ? REST_DEG + (amp * 7) / 10 : REST_DEG));
  buzz(on);
  digitalWrite(LED_PIN, state == CALM ? HIGH : (on ? HIGH : LOW));
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== FULL PROTOTYPE v2 (with accelerometer) starting ===");

  for (int i = 0; i < PADS; i++) pinMode(PAD_PIN[i], INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // same servo setup as the working standalone test
  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);

  Serial.println("Boot test: servo 60 -> 120 -> 90, one beep");
  servo.write(60);  delay(700);
  servo.write(120); delay(700);
  servo.write(REST_DEG); delay(500);
  servoDeg = REST_DEG;
  buzz(true); delay(150); buzz(false);

  if (IMU_ENABLED) {
    imuOk = imuInit();
    if (imuOk) {
      Serial.println("IMU ready. Keep the toy still for a second at start.");
    } else {
      Serial.println("IMU NOT found at 0x68 - running with touch only.");
      Serial.println("  Check: VCC->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22, AD0->GND.");
      Serial.println("  Try swapping SDA and SCL if the wiring looks right.");
    }
  }

  beatStart = lastTouchMs = millis();
  Serial.println("Ready. State: AGITATED. Stroke it or rock it gently to calm it.");
}

void loop() {
  static unsigned long lastLoop = millis();
  unsigned long now = millis();
  float dt = (now - lastLoop) / 1000.0f;
  lastLoop = now;

  readPads(now);
  updateImu(now);
  updateState(now, dt);
  updateOutputs(now);

  static unsigned long lastPrint = 0;
  if (!IMU_STREAM && now - lastPrint > 1000) {
    lastPrint = now;
    Serial.printf("[%s] comfort=%.1f held=%d rock=%c imu=%d dyn=%.2f,%.2f,%.2f servo=%d\n",
                  NAMES[state], comfort, anyPadHeld(),
                  rocking ? AXIS_NAME[rockAxis] : '-', imuOk,
                  dyn[0], dyn[1], dyn[2], servoDeg);
  }
}
