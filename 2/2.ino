/*
  Smart Plush Toy | Bench Prototype v0.2  (adds servo "heartbeat thump")
  Board : ESP32 WROOM dev board (Arduino IDE: "ESP32 Dev Module")
  Parts : touch sensor module (TTP223 type), buzzer, SG90-type micro servo
  Library: ESP32Servo (by Kevin Harrington) - install via Library Manager

  Behaviour (finite-state machine from the MVP plan):
    AGITATED -> SETTLING -> CALM -> SLEEP
  - Stroke / hold the touch pad  : the toy settles down (heartbeat slows, thump softens)
  - Stop touching while settling : slowly drifts back to AGITATED
  - 5 quick taps within 2 s      : (rough handling) back to AGITATED
  - No touch for 30 s in CALM    : SLEEP (silent, servo idle). Touch wakes it up.

  Output: "lub-dub" heartbeat on the servo (physical thump), buzzer and onboard LED.
  The servo's swing size is the "regulated" part: big thump when AGITATED,
  gentle thump when CALM.
*/

#include <ESP32Servo.h>

// ---------------- PIN CONFIG ----------------
#define TOUCH_PIN   27   // touch module I/O (OUT) pin
#define BUZZER_PIN  26   // buzzer (+) pin
#define SERVO_PIN   18   // servo signal (orange/yellow wire)
#define LED_PIN     2    // onboard LED on most ESP32 dev boards

// ---------------- HARDWARE OPTIONS ----------------
#define BUZZER_ENABLED  true   // set false to run servo-only (silent) while testing
#define BUZZER_PASSIVE  false  // false = ACTIVE buzzer, true = PASSIVE buzzer
#define BUZZ_FREQ_HZ    180    // only used for passive buzzer
#define TOUCH_ACTIVE_HIGH true // TTP223 outputs HIGH when touched

// ---------------- SERVO TUNING ----------------
const int SERVO_REST_DEG  = 90;   // resting angle
const int SERVO_AMP_AGITATED = 30; // swing (degrees) when agitated  -> keep within safe range
const int SERVO_AMP_CALM     = 10; // swing (degrees) when calm
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;

// ---------------- BEHAVIOUR TUNING ----------------
const uint32_t COMFORT_TO_SETTLING_MS = 3000;
const uint32_t COMFORT_TO_CALM_MS     = 10000;
const uint32_t SLEEP_TIMEOUT_MS       = 30000;
const uint8_t  TAPS_FOR_AGITATION     = 5;
const uint32_t TAP_WINDOW_MS          = 2000;
const uint32_t DEBOUNCE_MS            = 30;

const uint16_t BPM_AGITATED = 120;
const uint16_t BPM_CALM     = 60;

enum State { AGITATED, SETTLING, CALM, SLEEP };
State state = AGITATED;

// ---------------- INTERNAL VARIABLES ----------------
Servo thumpServo;
bool     servoAttached = false;
bool     touched = false;
bool     rawLast = false;
uint32_t rawChangedAt = 0;
uint32_t lastActivityMs = 0;
int32_t  comfortMs = 0;
uint32_t tapTimes[TAPS_FOR_AGITATION];
uint8_t  tapIdx = 0;
uint32_t beatStart = 0;

const char* stateName(State s) {
  switch (s) {
    case AGITATED: return "AGITATED";
    case SETTLING: return "SETTLING";
    case CALM:     return "CALM";
    default:       return "SLEEP";
  }
}

// ---------------- BUZZER ----------------
void buzzerSetup() {
#if BUZZER_ENABLED
  #if BUZZER_PASSIVE
    #if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcAttach(BUZZER_PIN, 2000, 8);
    #else
      ledcSetup(8, 2000, 8);          // channel 8 keeps clear of the servo library
      ledcAttachPin(BUZZER_PIN, 8);
    #endif
  #else
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
  #endif
#endif
}

void buzzerWrite(bool on) {
#if BUZZER_ENABLED
  #if BUZZER_PASSIVE
    uint32_t f = on ? BUZZ_FREQ_HZ : 0;
    #if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcWriteTone(BUZZER_PIN, f);
    #else
      ledcWriteTone(8, f);
    #endif
  #else
    digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
  #endif
#endif
}

// ---------------- SERVO ----------------
void servoWake() {
  if (!servoAttached) {
    thumpServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    servoAttached = true;
  }
}

void servoSleep() {
  if (servoAttached) {
    thumpServo.write(SERVO_REST_DEG);
    delay(150);                 // let it return to rest before releasing
    thumpServo.detach();        // stops jitter and saves power
    servoAttached = false;
  }
}

// ---------------- STATE CHANGE ----------------
void setState(State s, uint32_t now) {
  if (s == state) return;
  state = s;
  beatStart = now;
  if (s == AGITATED) comfortMs = 0;
  if (s == SETTLING && comfortMs < (int32_t)COMFORT_TO_SETTLING_MS)
    comfortMs = COMFORT_TO_SETTLING_MS;
  Serial.print("State -> ");
  Serial.println(stateName(s));
}

// ---------------- TOUCH INPUT ----------------
void readTouch(uint32_t now) {
  bool raw = digitalRead(TOUCH_PIN) == (TOUCH_ACTIVE_HIGH ? HIGH : LOW);
  if (raw != rawLast) {
    rawLast = raw;
    rawChangedAt = now;
  }
  if ((now - rawChangedAt) >= DEBOUNCE_MS && raw != touched) {
    touched = raw;
    if (touched) {
      lastActivityMs = now;
      tapTimes[tapIdx] = now;
      tapIdx = (tapIdx + 1) % TAPS_FOR_AGITATION;
      Serial.println("Touch: ON");
    } else {
      Serial.println("Touch: OFF");
    }
  }
}

bool tooManyTaps(uint32_t now) {
  uint32_t oldest = tapTimes[tapIdx];
  return oldest != 0 && (now - oldest) <= TAP_WINDOW_MS;
}

// ---------------- STATE MACHINE ----------------
void updateState(uint32_t now, uint32_t dt) {
  if (touched) lastActivityMs = now;

  if (state != SLEEP && state != AGITATED && tooManyTaps(now)) {
    memset(tapTimes, 0, sizeof(tapTimes));
    Serial.println("Rapid tapping detected!");
    setState(AGITATED, now);
    return;
  }

  switch (state) {
    case AGITATED:
      if (touched) comfortMs += dt;
      if (comfortMs >= (int32_t)COMFORT_TO_SETTLING_MS) setState(SETTLING, now);
      break;

    case SETTLING:
      if (touched) comfortMs += dt;
      else         comfortMs -= dt / 2;
      if (comfortMs >= (int32_t)COMFORT_TO_CALM_MS) setState(CALM, now);
      else if (comfortMs <= 0)                      setState(AGITATED, now);
      break;

    case CALM:
      if (now - lastActivityMs > SLEEP_TIMEOUT_MS) setState(SLEEP, now);
      break;

    case SLEEP:
      if (touched) {
        comfortMs = COMFORT_TO_SETTLING_MS;
        setState(SETTLING, now);
      }
      break;
  }
}

// ---------------- HEARTBEAT REGULATION ----------------
// 0.0 = fully agitated, 1.0 = fully calm
float calmness() {
  if (state == AGITATED) return 0.0f;
  if (state == CALM)     return 1.0f;
  float p = (float)(comfortMs - (int32_t)COMFORT_TO_SETTLING_MS) /
            (float)(COMFORT_TO_CALM_MS - COMFORT_TO_SETTLING_MS);
  if (p < 0) p = 0;
  if (p > 1) p = 1;
  return p;
}

uint16_t currentBpm() {
  return BPM_AGITATED + (int)((BPM_CALM - BPM_AGITATED) * calmness());
}

int currentAmpDeg() {
  return SERVO_AMP_AGITATED + (int)((SERVO_AMP_CALM - SERVO_AMP_AGITATED) * calmness());
}

void updateOutputs(uint32_t now) {
  if (state == SLEEP) {
    buzzerWrite(false);
    digitalWrite(LED_PIN, LOW);
    servoSleep();
    return;
  }

  servoWake();

  uint32_t period = 60000UL / currentBpm();
  if (now - beatStart >= period) beatStart += period;
  uint32_t phase = now - beatStart;

  // "lub-dub": two short pulses at the start of each beat
  // servo needs a little longer than the buzzer to physically move
  uint32_t pulse = (state == CALM) ? 60 : 70;
  uint32_t gap   = 70;
  bool on = (phase < pulse) || (phase >= pulse + gap && phase < pulse + gap + pulse);

  // the second "dub" beat is a little softer than the first "lub"
  bool secondBeat = (phase >= pulse + gap);
  int amp = currentAmpDeg();
  if (secondBeat) amp = (amp * 7) / 10;

  thumpServo.write(on ? SERVO_REST_DEG + amp : SERVO_REST_DEG);
  buzzerWrite(on);
  digitalWrite(LED_PIN, (state == CALM) ? HIGH : (on ? HIGH : LOW));
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(115200);
  pinMode(TOUCH_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  buzzerSetup();

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  thumpServo.setPeriodHertz(50);
  servoWake();
  thumpServo.write(SERVO_REST_DEG);

  // startup self-test: two beeps + a small servo nudge = wiring OK
  for (int i = 0; i < 2; i++) {
    buzzerWrite(true);  digitalWrite(LED_PIN, HIGH);
    thumpServo.write(SERVO_REST_DEG + 20);
    delay(150);
    buzzerWrite(false); digitalWrite(LED_PIN, LOW);
    thumpServo.write(SERVO_REST_DEG);
    delay(150);
  }

  uint32_t now = millis();
  beatStart = now;
  lastActivityMs = now;
  Serial.println("Prototype v0.2 ready. State: AGITATED. Stroke the touch pad to calm it.");
}

void loop() {
  static uint32_t last = millis();
  uint32_t now = millis();
  uint32_t dt = now - last;
  last = now;

  readTouch(now);
  updateState(now, dt);
  updateOutputs(now);
}