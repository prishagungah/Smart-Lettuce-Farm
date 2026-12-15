// Smart Lettuce Farm - Arduino Uno
// States: NORMAL, COOLING, WATERING, ALARM
// Timing uses millis() instead of delay(). The only blocking call is
// pulseIn() for the ultrasonic echo (max 25 ms, see report note).

// ---- Pins ----
const byte PIN_LID = 2;          // interrupt pin
const byte PIN_PUMP = 4;
const byte PIN_FAN = 5;
const byte PIN_LIGHT = 6;
const byte PIN_TRIG = 7;
const byte PIN_ECHO = 8;
const byte PIN_BUZZER = 12;
const byte PIN_ALARM_LED = 13;
const byte PIN_TEMP = A0;

// ---- Thresholds (my own values; justify or replace in your report) ----
const float COOL_ON_C = 28.0, COOL_OFF_C = 26.0;      // fan on/off
const float HOT_ALARM_C = 35.0, HOT_CLEAR_C = 30.0;   // alarm on/clear
// Distance from sensor to water surface. GreenLab used 10 cm as "empty"
// (Volosciuc et al., 2024). The gap between the two values stops flicker.
const float TANK_EMPTY_CM = 10.0, TANK_REFILLED_CM = 8.0;

// ---- Time compression: 1 s here = 1 h in real life ----
// Day/night 14 h / 10 h (Lee et al., 2023)
const unsigned long DAY_MS = 14000UL, NIGHT_MS = 10000UL;
// Water saving: watering half as often at night, short pump bursts
const unsigned long WATER_GAP_DAY = 20000UL, WATER_GAP_NIGHT = 40000UL;
const unsigned long WATER_RUN_MS = 3000UL;
const unsigned long LOOP_MS = 200UL, REPORT_MS = 2000UL;

enum State { NORMAL, COOLING, WATERING, ALARM };
const char* NAMES[] = {"NORMAL", "COOLING", "WATERING", "ALARM"};
State state = NORMAL;
State prevState = NORMAL;        // used for state-change detection (SOB 16)

volatile bool lidOpen = false;   // changed inside the interrupt
bool tankEmpty = false, tooHot = false, isDay = true;
float tempC = 0, distCm = 0;
unsigned long lastLoop = 0, lastReport = 0, lastWater = 0, waterStart = 0;

// Interrupt routine: short and fast. When the lid changes, it cuts the
// pump and fan at once, without waiting for the main loop (SOB 17).
void lidISR() {
  lidOpen = (digitalRead(PIN_LID) == HIGH);   // HIGH = switch open = lid open
  if (lidOpen) {
    digitalWrite(PIN_PUMP, LOW);
    digitalWrite(PIN_FAN, LOW);
  }
}

void setup() {
  pinMode(PIN_LID, INPUT_PULLUP);
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  pinMode(PIN_LIGHT, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_ALARM_LED, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  lidOpen = (digitalRead(PIN_LID) == HIGH);
  attachInterrupt(digitalPinToInterrupt(PIN_LID), lidISR, CHANGE);
  Serial.begin(9600);
}

void loop() {
  unsigned long now = millis();
  if (now - lastLoop < LOOP_MS) return;       // non-blocking timer
  lastLoop = now;

  readSensors(now);
  updateState(now);
  driveOutputs();
  report(now);
}

float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000UL);  // give up after 25 ms
  if (us == 0) return -1;                               // no echo
  return us * 0.0343 / 2.0;                             // sound there and back
}

void readSensors(unsigned long now) {
  float volts = analogRead(PIN_TEMP) * 5.0 / 1024.0;
  tempC = (volts - 0.5) * 100.0;              // TMP36 formula

  distCm = readDistanceCm();
  // No echo (-1) is treated as an empty tank: the safe failure
  if (distCm < 0 || distCm > TANK_EMPTY_CM) tankEmpty = true;
  else if (distCm < TANK_REFILLED_CM) tankEmpty = false;

  if (tempC >= HOT_ALARM_C) tooHot = true;
  else if (tempC <= HOT_CLEAR_C) tooHot = false;

  isDay = (now % (DAY_MS + NIGHT_MS)) < DAY_MS;
}

void updateState(unsigned long now) {
  // Safety first: any fault forces ALARM
  if (lidOpen || tankEmpty || tooHot) { state = ALARM; return; }
  if (state == ALARM) state = NORMAL;         // all faults cleared

  switch (state) {
    case NORMAL:
      if (tempC >= COOL_ON_C) {
        state = COOLING;
      } else if (now - lastWater >= (isDay ? WATER_GAP_DAY : WATER_GAP_NIGHT)) {
        state = WATERING;
        waterStart = now;
      }
      break;
    case COOLING:
      if (tempC <= COOL_OFF_C) state = NORMAL;
      break;
    case WATERING:
      if (now - waterStart >= WATER_RUN_MS) {
        lastWater = now;
        state = NORMAL;
      }
      break;
    default:
      break;
  }
}

void driveOutputs() {
  bool lid = lidOpen;
  // Light follows the day/night schedule; off in an alarm
  digitalWrite(PIN_LIGHT, (isDay && state != ALARM) ? HIGH : LOW);
  // Pump runs only while WATERING and the lid is closed
  digitalWrite(PIN_PUMP, (state == WATERING && !lid) ? HIGH : LOW);
  // In an overheating alarm the fan stays ON to help cool the box
  bool fanOn = (state == COOLING) || (state == ALARM && tooHot);
  digitalWrite(PIN_FAN, (fanOn && !lid) ? HIGH : LOW);
  // Alarm LED and buzzer
  digitalWrite(PIN_ALARM_LED, state == ALARM ? HIGH : LOW);
  if (state == ALARM) tone(PIN_BUZZER, 1000); else noTone(PIN_BUZZER);
}

void report(unsigned long now) {
  // Print on every state change, plus every 2 s
  if (state != prevState || now - lastReport >= REPORT_MS) {
    Serial.print(NAMES[state]);
    Serial.print(" | temp "); Serial.print(tempC, 1);
    Serial.print(" C | water dist "); Serial.print(distCm, 1);
    Serial.print(" cm | "); Serial.print(isDay ? "DAY" : "NIGHT");
    Serial.print(" | lid "); Serial.print(lidOpen ? "OPEN" : "closed");
    Serial.print(" | tank "); Serial.println(tankEmpty ? "EMPTY" : "ok");
    prevState = state;
    lastReport = now;
  }
}