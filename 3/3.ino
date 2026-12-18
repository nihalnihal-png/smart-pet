/*
  FULL PROTOTYPE: 3 touch pads + servo + buzzer
  Stroke detection + agitation / calming state machine + heartbeat output

  Pads  : LEFT OUT->GPIO25 | MIDDLE OUT->GPIO27 | RIGHT OUT->GPIO23
          (pad VCC -> 3V3, GND -> GND)
  Servo : signal -> GPIO18 | red -> 5V/VIN | brown -> GND
  Buzzer: + -> GPIO26 | - -> GND   (active buzzer)
  Library: ESP32Servo

  STATES    AGITATED -> SETTLING -> CALM -> SLEEP
  CALMING   gentle stroke  : comfort +GENTLE_GAIN
            holding a pad  : comfort +HOLD_GAIN per second
  AGITATING fast swipe     : comfort -FAST_PENALTY
            poking one pad 4x quickly : straight back to AGITATED
            no touch       : comfort drains slowly (AGITATED/SETTLING)
  OUTPUT    "lub-dub" heartbeat on servo + buzzer + LED.
            Agitated = fast + big thump, Calm = slow + small thump.
*/
#include <ESP32Servo.h>

// ---------------- PINS ----------------
const int PADS = 3;
const int PAD_PIN[PADS] = {25, 27, 23};
const char* PAD_NAME[PADS] = {"LEFT", "MIDDLE", "RIGHT"};
#define BUZZER_PIN 26
#define SERVO_PIN  18
#define LED_PIN    2

// ---------------- TUNING ----------------
const bool USE_BUZZER = true;          // false = servo only
const int  REST_DEG = 90;
const int  AMP_AGITATED = 35;          // thump size (deg) when agitated
const int  AMP_CALM     = 12;          // thump size when calm
const int  BPM_AGITATED = 120;
const int  BPM_CALM     = 60;

const float COMFORT_MAX      = 10.0f;
const float GENTLE_GAIN      = 1.0f;   // per gentle stroke
const float FAST_PENALTY     = 2.0f;   // per fast / rough stroke
const float HOLD_GAIN        = 0.25f;  // per second while a pad is held
const float DRAIN_PER_SEC    = 0.3f;   // when untouched for IDLE_DRAIN_MS
const unsigned long IDLE_DRAIN_MS = 2000;
const float TO_SETTLING = 3.0f;        // comfort needed to leave AGITATED
const float TO_CALM     = 10.0f;       // comfort needed for CALM
const float CALM_DROP   = 6.0f;        // CALM falls back to SETTLING below this
const unsigned long SLEEP_AFTER_MS = 30000;

const unsigned long DEBOUNCE_MS = 25;
const unsigned long MAX_STEP_MS = 700; // max gap between pads for a stroke
const unsigned long GENTLE_MS   = 250; // gap >= this = gentle, below = fast
const unsigned long POKE_MS     = 600; // same pad pressed again within this
const int POKES_TO_AGITATE      = 3;   // repeats (4 presses) = poking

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
unsigned long lastTouchMs = 0;
unsigned long beatStart = 0;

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
  if (held) lastTouchMs = now;

  if (state != SLEEP && state != CALM) {
    if (held) comfort = clampComfort(comfort + HOLD_GAIN * dt);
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
      if (held || (now - lastTouchMs) < 200) {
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
    return;
  }

  float c = calmness();
  int bpm = BPM_AGITATED + (int)((BPM_CALM - BPM_AGITATED) * c);
  int amp = AMP_AGITATED + (int)((AMP_CALM - AMP_AGITATED) * c);
  unsigned long period = 60000UL / bpm;

  if (now - beatStart >= period) beatStart += period;
  unsigned long ph = now - beatStart;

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
  Serial.println("=== FULL PROTOTYPE starting ===");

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

  beatStart = lastTouchMs = millis();
  Serial.println("Ready. State: AGITATED. Stroke slowly across the pads to calm it.");
}

void loop() {
  static unsigned long lastLoop = millis();
  unsigned long now = millis();
  float dt = (now - lastLoop) / 1000.0f;
  lastLoop = now;

  readPads(now);
  updateState(now, dt);
  updateOutputs(now);

  static unsigned long lastPrint = 0;
  if (now - lastPrint > 1000) {
    lastPrint = now;
    Serial.printf("[%s] comfort=%.1f held=%d servo=%d\n",
                  NAMES[state], comfort, anyPadHeld(), servoDeg);
  }
}
