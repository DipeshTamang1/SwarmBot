// Motor pins (calibrated forward polarity)
const int PWMA = 25;
const int AIN2 = 26;
const int AIN1 = 27;
const int STBY = 23;
const int BIN1 = 14;
const int BIN2 = 16;
const int PWMB = 13;

// Temporary IR sensor pins (share common GND with ESP32)
const int IR_A = 18;
const int IR_B = 19;

float scaleA = 1.0000;
float scaleB = 1.0000;

const int ALIGN_PWM = 125;
const int TEST_PWM = 210;
const unsigned long DEBOUNCE_MS = 380;
const unsigned long STEP_DURATION_MS = 10000;
const unsigned long VERIFY_DURATION_MS = 30000;
const float TARGET_TOLERANCE = 0.80;
const int WHITE_STATE = LOW;

void applyForward(int baseSpeed) {
  int pwmA = constrain((int)round(baseSpeed * scaleA), 0, 255);
  int pwmB = constrain((int)round(baseSpeed * scaleB), 0, 255);

  digitalWrite(AIN2, HIGH);
  digitalWrite(AIN1, LOW);
  analogWrite(PWMA, pwmA);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, pwmB);
}

void brakeMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 0);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 0);
}

void stopMotors() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, 0);
}

bool whiteAdjust() {
  Serial.println("=== STEP 1: ALIGNING WHITE STICKERS TO IR SENSORS ===");

  if (digitalRead(IR_A) != WHITE_STATE) {
    Serial.println("Creeping Wheel A until white sticker reaches IR1...");
    digitalWrite(AIN2, HIGH);
    digitalWrite(AIN1, LOW);
    analogWrite(PWMA, ALIGN_PWM);

    unsigned long t0 = millis();
    while (digitalRead(IR_A) != WHITE_STATE) {
      if (millis() - t0 > 5000) {
        brakeMotors();
        Serial.println("Error: Wheel A timeout! Check IR1 sensor or increase ALIGN_PWM.");
        return false;
      }
      delay(1);
    }
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, 0);
  }
  Serial.println("  -> Wheel A aligned on IR1!");
  delay(400);

  if (digitalRead(IR_B) != WHITE_STATE) {
    Serial.println("Creeping Wheel B until white sticker reaches IR2...");
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, ALIGN_PWM);

    unsigned long t0 = millis();
    while (digitalRead(IR_B) != WHITE_STATE) {
      if (millis() - t0 > 5000) {
        brakeMotors();
        Serial.println("Error: Wheel B timeout! Check IR2 sensor or increase ALIGN_PWM.");
        return false;
      }
      delay(1);
    }
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, 0);
  }
  Serial.println("  -> Wheel B aligned on IR2!");
  delay(500);
  return true;
}

void measureRotations(unsigned long durationMs, unsigned long &outCountA, unsigned long &outCountB) {
  outCountA = 0;
  outCountB = 0;
  unsigned long lastTrigA = 0, lastTrigB = 0;
  int lastStateA = digitalRead(IR_A);
  int lastStateB = digitalRead(IR_B);

  unsigned long startMillis = millis();
  while (millis() - startMillis < durationMs) {
    unsigned long now = millis();
    int curStateA = digitalRead(IR_A);
    int curStateB = digitalRead(IR_B);

    if (curStateA == WHITE_STATE && lastStateA != WHITE_STATE && (now - lastTrigA > DEBOUNCE_MS)) {
      outCountA++;
      lastTrigA = now;
    }
    if (curStateB == WHITE_STATE && lastStateB != WHITE_STATE && (now - lastTrigB > DEBOUNCE_MS)) {
      outCountB++;
      lastTrigB = now;
    }

    lastStateA = curStateA;
    lastStateB = curStateB;
    delay(1);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(IR_A, INPUT_PULLUP);
  pinMode(IR_B, INPUT_PULLUP);

  digitalWrite(STBY, HIGH);
  delay(1000);

  if (!whiteAdjust()) {
    stopMotors();
    return;
  }

  Serial.println("STARTING MOTORS - Discarding 10s warm-up...");
  applyForward(TEST_PWM);

  for (int i = 10; i > 0; i--) {
    Serial.print("Warm-up: ");
    Serial.print(i);
    Serial.println("s");
    delay(1000);
  }

  Serial.println("STARTING AUTO-TUNE...");
  int lockedStreak = 0;
  int stepNum = 0;

  while (lockedStreak < 3 && stepNum < 20) {
    stepNum++;
    unsigned long countA = 0, countB = 0;
    measureRotations(STEP_DURATION_MS, countA, countB);

    if (countA < 3 || countB < 3) {
      Serial.println("Error: Missing sticker detections.");
      stopMotors();
      return;
    }

    float rpmA = (float)countA * (60000.0 / STEP_DURATION_MS);
    float rpmB = (float)countB * (60000.0 / STEP_DURATION_MS);
    float diff = abs(rpmA - rpmB) / max(rpmA, rpmB) * 100.0;

    Serial.print("Step ");
    Serial.print(stepNum);
    Serial.print(" | A: ");
    Serial.print(rpmA, 1);
    Serial.print(" RPM | B: ");
    Serial.print(rpmB, 1);
    Serial.print(" RPM | Diff: ");
    Serial.print(diff, 2);
    Serial.print("% | Scale A/B: ");
    Serial.print(scaleA, 4);
    Serial.print(" / ");
    Serial.println(scaleB, 4);

    if (diff <= TARGET_TOLERANCE) {
      lockedStreak++;
    } else {
      lockedStreak = 0;
      if (rpmA > rpmB) {
        if (scaleB < 1.0000f) {
          float ratio = rpmB / rpmA;
          scaleB = min(1.0000f, scaleB / (1.0f - (1.0f - ratio) * 0.5f));
        } else {
          float ratio = rpmB / rpmA;
          scaleA = max(0.65f, scaleA * (1.0f - (1.0f - ratio) * 0.5f));
        }
      } else {
        if (scaleA < 1.0000f) {
          float ratio = rpmA / rpmB;
          scaleA = min(1.0000f, scaleA / (1.0f - (1.0f - ratio) * 0.5f));
        } else {
          float ratio = rpmA / rpmB;
          scaleB = max(0.65f, scaleB * (1.0f - (1.0f - ratio) * 0.5f));
        }
      }
      applyForward(TEST_PWM);
      delay(500);
    }
  }

  Serial.println("\nRUNNING 30-SECOND FINAL VERIFICATION...");
  unsigned long verA = 0, verB = 0;
  measureRotations(VERIFY_DURATION_MS, verA, verB);
  stopMotors();

  float finalRpmA = (float)verA * (60000.0 / VERIFY_DURATION_MS);
  float finalRpmB = (float)verB * (60000.0 / VERIFY_DURATION_MS);
  float finalDiff = abs(finalRpmA - finalRpmB) / max(finalRpmA, finalRpmB) * 100.0;

  Serial.println("\n=== VERIFICATION COMPLETE ===");
  Serial.print("Verified RPM A/B: ");
  Serial.print(finalRpmA, 2);
  Serial.print(" / ");
  Serial.print(finalRpmB, 2);
  Serial.print(" | Diff: ");
  Serial.print(finalDiff, 2);
  Serial.println("%");

  Serial.println("\n--- COPY INTO 03_esp32_bot_udp.ino ---");
  Serial.print("SCALE_A = ");
  Serial.print(scaleA, 4);
  Serial.print(", SCALE_B = ");
  Serial.println(scaleB, 4);
}

void loop() {
}
