/*
  Smart Plush Toy | Bench Prototype v0.1
  Board : ESP32 WROOM dev board (Arduino IDE: "ESP32 Dev Module")
  Parts : 1x touch sensor module (TTP223 type), 1x buzzer

  Behaviour (finite-state machine from the MVP plan):
    AGITATED -> SETTLING -> CALM -> SLEEP
  - Stroke / hold the touch pad  : the toy settles down (heartbeat slows)
  - Stop touching while settling : slowly drifts back to AGITATED
  - 5 quick taps within 2 s      : (rough handling) back to AGITATED
  - No touch for 30 s in CALM    : SLEEP (silent). Touch wakes it up.

  Output: "lub-dub" heartbeat on the buzzer + onboard LED (GPIO2).
*/

// ---------------- PIN CONFIG ----------------
#define TOUCH_PIN   27   // touch module I/O (OUT) pin
#define BUZZER_PIN  26   // buzzer (+) pin
#define LED_PIN     2    // onboard LED on most ESP32 dev boards

// ---------------- HARDWARE OPTIONS ----------------
#define BUZZER_PASSIVE  false  // false = ACTIVE buzzer (beeps by itself when powered)
                               // true  = PASSIVE buzzer (needs a tone from the ESP32)
#define BUZZ_FREQ_HZ    180    // only used for passive buzzer (low = more "thump")
#define TOUCH_ACTIVE_HIGH true // TTP223 outputs HIGH when touched

// ---------------- BEHAVIOUR TUNING ----------------
const uint32_t COMFORT_TO_SETTLING_MS = 3000;   // cumulative touch to leave AGITATED
const uint32_t COMFORT_TO_CALM_MS     = 10000;  // comfort level needed for CALM
const uint32_t SLEEP_TIMEOUT_MS       = 30000;  // idle time in CALM before SLEEP
const uint8_t  TAPS_FOR_AGITATION     = 5;      // rapid taps that upset the toy
const uint32_t TAP_WINDOW_MS          = 2000;
const uint32_t DEBOUNCE_MS            = 30;

const uint16_t BPM_AGITATED = 120;
const uint16_t BPM_CALM     = 60;

enum State { AGITATED, SETTLING, CALM, SLEEP };
State state = AGITATED;

// ---------------- INTERNAL VARIABLES ----------------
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
#if BUZZER_PASSIVE
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(BUZZER_PIN, 2000, 8);
  #else
    ledcSetup(0, 2000, 8);
    ledcAttachPin(BUZZER_PIN, 0);
  #endif
#else
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
#endif
}

void buzzerWrite(bool on) {
#if BUZZER_PASSIVE
  uint32_t f = on ? BUZZ_FREQ_HZ : 0;
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteTone(BUZZER_PIN, f);
  #else
    ledcWriteTone(0, f);
  #endif
#else
  digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
#endif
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
      // record tap time (rising edge) for rough-handling detection
      tapTimes[tapIdx] = now;
      tapIdx = (tapIdx + 1) % TAPS_FOR_AGITATION;
      Serial.println("Touch: ON");
    } else {
      Serial.println("Touch: OFF");
    }
  }
}

bool tooManyTaps(uint32_t now) {
  // the oldest stored tap is at tapIdx; all slots must be filled and recent
  uint32_t oldest = tapTimes[tapIdx];
  return oldest != 0 && (now - oldest) <= TAP_WINDOW_MS;
}

// ---------------- STATE MACHINE ----------------
void updateState(uint32_t now, uint32_t dt) {
  if (touched) lastActivityMs = now;

  // rough handling: rapid tapping upsets the toy in any awake state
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
      else         comfortMs -= dt / 2;     // drifts back at half speed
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

// ---------------- HEARTBEAT OUTPUT ----------------
uint16_t currentBpm() {
  if (state == AGITATED) return BPM_AGITATED;
  if (state == CALM)     return BPM_CALM;
  // SETTLING: interpolate BPM_AGITATED -> BPM_CALM with comfort level
  float p = (float)(comfortMs - (int32_t)COMFORT_TO_SETTLING_MS) /
            (float)(COMFORT_TO_CALM_MS - COMFORT_TO_SETTLING_MS);
  if (p < 0) p = 0;
  if (p > 1) p = 1;
  return BPM_AGITATED + (int)((BPM_CALM - BPM_AGITATED) * p);
}

void updateOutputs(uint32_t now) {
  if (state == SLEEP) {
    buzzerWrite(false);
    digitalWrite(LED_PIN, LOW);
    return;
  }

  uint32_t period = 60000UL / currentBpm();
  if (now - beatStart >= period) beatStart += period;
  uint32_t phase = now - beatStart;

  // "lub-dub": two short pulses at the start of each beat
  uint32_t pulse = (state == CALM) ? 35 : 50;   // softer / shorter when calm
  uint32_t gap   = 80;
  bool on = (phase < pulse) || (phase >= pulse + gap && phase < pulse + gap + pulse);

  buzzerWrite(on);
  // LED: follows the heartbeat; steady glow when CALM
  digitalWrite(LED_PIN, (state == CALM) ? HIGH : (on ? HIGH : LOW));
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(115200);
  pinMode(TOUCH_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  buzzerSetup();

  // startup self-test: two short beeps = buzzer wiring OK
  for (int i = 0; i < 2; i++) {
    buzzerWrite(true);  digitalWrite(LED_PIN, HIGH); delay(120);
    buzzerWrite(false); digitalWrite(LED_PIN, LOW);  delay(120);
  }

  uint32_t now = millis();
  beatStart = now;
  lastActivityMs = now;
  Serial.println("Prototype ready. State: AGITATED. Stroke the touch pad to calm it.");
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