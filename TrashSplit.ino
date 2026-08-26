#include <CheapStepper.h>
#include <Servo.h>

const bool INVERT_STEPPER_DIR = false;
const int TURN_DEGREES = 120;

const uint8_t PIN_ULTRA_TRIG = 2;
const uint8_t PIN_ULTRA_ECHO = 3;
const uint8_t PIN_PROXI = 6;
const uint8_t PIN_DO = 5;
const uint8_t PIN_SERVO = 7;

const uint8_t IN1 = 8;
const uint8_t IN2 = 9;
const uint8_t IN3 = 10;
const uint8_t IN4 = 11;

Servo servo1;
CheapStepper stepper(IN1, IN2, IN3, IN4);

const int DETECT_DISTANCE_CM = 4;
const unsigned long ULTRA_DEBOUNCE_MS = 600;
unsigned long lastUltraTime = 0;

const unsigned long PROXI_DEBOUNCE_MS = 400;
unsigned long lastProxiTime = 0;

const int LID_CLOSED_US = 1100;
const int LID_OPEN_US = 2400;
const int RAMP_STEP_US = 20;
const int RAMP_DELAY_MS = 12;
const unsigned long LID_OPEN_MS = 1500;
const unsigned long STEP_SETTLE_MS = 160;

const int DO_WET_STATE = LOW;
const int DO_STABLE_READS = 6;
const int DO_SAMPLE_DELAY_MS = 30;

const int PROXI_SAMPLES_FOR_POLARITY = 12;
const int PROXI_CONFIRM_SAMPLES = 8;
const int PROXI_CONFIRM_THRESHOLD = 6;

void setup() {
  Serial.begin(9600);

  pinMode(PIN_ULTRA_TRIG, OUTPUT);
  pinMode(PIN_ULTRA_ECHO, INPUT);
  pinMode(PIN_PROXI, INPUT_PULLUP);
  pinMode(PIN_DO, INPUT);

  stepper.setRpm(17);

  servo1.attach(PIN_SERVO);
  servo1.writeMicroseconds(LID_CLOSED_US);

  delay(300);

  Serial.println("Project-2: Immediate metal trigger + Ultrasonic wet/dry (NO buzzer)");
}

long readUltrasonicCM() {
  digitalWrite(PIN_ULTRA_TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(PIN_ULTRA_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRA_TRIG, LOW);

  long duration = pulseIn(PIN_ULTRA_ECHO, HIGH, 30000UL);

  if (duration == 0) return 999;

  return duration / 58;
}

int readDoStableRaw() {
  int first = digitalRead(PIN_DO);

  for (int i = 1; i < DO_STABLE_READS; i++) {
    delay(DO_SAMPLE_DELAY_MS);

    if (digitalRead(PIN_DO) != first) return -1;
  }

  return first;
}

void stepperCW(int deg) {
  if (!INVERT_STEPPER_DIR) stepper.moveDegreesCW(deg);
  else stepper.moveDegreesCCW(deg);
}

void stepperCCW(int deg) {
  if (!INVERT_STEPPER_DIR) stepper.moveDegreesCCW(deg);
  else stepper.moveDegreesCW(deg);
}

void rampServoMicroseconds(int target_us) {
  static int last_us = LID_CLOSED_US;

  if (last_us < 800 || last_us > 2500) {
    last_us = LID_CLOSED_US;
  }

  if (target_us == last_us) return;

  if (target_us > last_us) {
    for (int us = last_us; us <= target_us; us += RAMP_STEP_US) {
      servo1.writeMicroseconds(us);
      delay(RAMP_DELAY_MS);
    }
  } else {
    for (int us = last_us; us >= target_us; us -= RAMP_STEP_US) {
      servo1.writeMicroseconds(us);
      delay(RAMP_DELAY_MS);
    }
  }

  servo1.writeMicroseconds(target_us);
  last_us = target_us;
}

void openLidSmooth() {
  Serial.println("LID: opening");
  rampServoMicroseconds(LID_OPEN_US);
}

void closeLidSmooth() {
  Serial.println("LID: closing");
  rampServoMicroseconds(LID_CLOSED_US);
}

bool isMetalDetected() {
  pinMode(PIN_PROXI, INPUT_PULLUP);

  int high1 = 0, low1 = 0;

  for (int i = 0; i < PROXI_SAMPLES_FOR_POLARITY; i++) {
    int v = digitalRead(PIN_PROXI);

    if (v == HIGH) high1++;
    else low1++;

    delay(6);
  }

  pinMode(PIN_PROXI, INPUT);

  int high2 = 0, low2 = 0;

  for (int i = 0; i < PROXI_SAMPLES_FOR_POLARITY; i++) {
    int v = digitalRead(PIN_PROXI);

    if (v == HIGH) high2++;
    else low2++;

    delay(6);
  }

  int totalHigh = high1 + high2;
  int totalLow = low1 + low2;

  int idleLevel = (totalHigh > totalLow) ? HIGH : LOW;
  int activeIf = (idleLevel == HIGH) ? LOW : HIGH;

  Serial.print("PROXI idleH=");
  Serial.print(totalHigh);
  Serial.print(" idleL=");
  Serial.print(totalLow);
  Serial.print(" -> idle=");
  Serial.print(idleLevel);
  Serial.print(" activeIf=");
  Serial.println(activeIf);

  int actCount = 0;

  Serial.print("PROXI samples: ");

  for (int i = 0; i < PROXI_CONFIRM_SAMPLES; i++) {
    int v = digitalRead(PIN_PROXI);

    Serial.print(v);
    Serial.print(' ');

    if (v == activeIf) actCount++;

    delay(10);
  }

  Serial.println();

  Serial.print("PROXI actCount = ");
  Serial.println(actCount);

  bool detected = (actCount >= PROXI_CONFIRM_THRESHOLD);

  Serial.print("metalDetected = ");
  Serial.println(detected ? "YES" : "NO");

  return detected;
}

void metalSequence() {
  Serial.println("SEQUENCE -> METAL (immediate)");

  closeLidSmooth();
  delay(120);

  stepperCCW(TURN_DEGREES);
  delay(STEP_SETTLE_MS);

  openLidSmooth();
  delay(LID_OPEN_MS);

  closeLidSmooth();
  delay(120);

  stepperCW(TURN_DEGREES);
  delay(STEP_SETTLE_MS);

  closeLidSmooth();
}

void wetSequence() {
  Serial.println("SEQUENCE -> WET");

  closeLidSmooth();
  delay(120);

  stepperCW(TURN_DEGREES);
  delay(STEP_SETTLE_MS);

  openLidSmooth();
  delay(LID_OPEN_MS);

  closeLidSmooth();
  delay(120);

  stepperCCW(TURN_DEGREES);
  delay(STEP_SETTLE_MS);

  closeLidSmooth();
}

void drySequence() {
  Serial.println("SEQUENCE -> DRY");

  closeLidSmooth();
  delay(120);

  openLidSmooth();
  delay(LID_OPEN_MS);

  closeLidSmooth();
}

void loop() {
  if (millis() - lastProxiTime > PROXI_DEBOUNCE_MS) {
    bool metalNow = isMetalDetected();

    if (metalNow) {
      lastProxiTime = millis();
      metalSequence();
      return;
    }
  }

  long dist = readUltrasonicCM();

  if (dist <= DETECT_DISTANCE_CM) {
    unsigned long now = millis();

    if (now - lastUltraTime < ULTRA_DEBOUNCE_MS) return;

    lastUltraTime = now;

    Serial.print("PRESENCE at ");
    Serial.print(dist);
    Serial.println(" cm");

    bool metal = isMetalDetected();

    if (metal) {
      if (millis() - lastProxiTime > PROXI_DEBOUNCE_MS) {
        lastProxiTime = millis();
        metalSequence();
      }

      return;
    }

    int doRaw = readDoStableRaw();

    Serial.print("DO stable raw = ");
    Serial.println(doRaw);

    if (doRaw == -1) {
      Serial.println("DO unstable -> DRY");
      drySequence();
      return;
    } else {
      bool isWet = (doRaw == DO_WET_STATE);

      Serial.print("DO indicates wet? ");
      Serial.println(isWet ? "YES" : "NO");

      if (isWet) wetSequence();
      else drySequence();

      return;
    }
  }

  delay(80);
}
