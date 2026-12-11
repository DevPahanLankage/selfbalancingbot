/*
  Arduino Uno + TB6612FNG: short, unloaded motor tests using USB Serial Monitor.
  Upload with motor power disconnected. Serial Monitor: 115200 baud.

  STBY -> D4 (REMOVE the old STBY-to-GND jumper first).
  PWMA -> D5, AIN1 -> D7, AIN2 -> D8, motor A -> AO1/AO2.
  PWMB -> D6, BIN1 -> D9, BIN2 -> D12, motor B -> BO1/BO2.
  Existing driver VCC -> Uno 5V; existing logic GND -> Uno GND.
  VM needs a separate, checked motor supply with common GND.
  Keep the buck converter disconnected for this USB-powered test setup.

  Commands: 1 = A one direction, 2 = A opposite direction,
            3 = B one direction, 4 = B opposite direction, s = stop.
  Each command runs one motor at PWM 96/255 for at most 400 ms.
  Further test commands received during a run are ignored; stop always works.
  No motor starts automatically at startup/reset. No Bluetooth commands used.
  This tests free-running motors only; it does not verify loaded suitability.
*/

const uint8_t STBY_PIN = 4;
const uint8_t PWMA_PIN = 5;
const uint8_t PWMB_PIN = 6;
const uint8_t AIN1_PIN = 7;
const uint8_t AIN2_PIN = 8;
const uint8_t BIN1_PIN = 9;
const uint8_t BIN2_PIN = 12;
const uint8_t TEST_PWM = 96;
const unsigned long TEST_TIME_MS = 400;

bool motorRunning = false;
unsigned long motorStarted = 0;

void stopMotors() {
  digitalWrite(STBY_PIN, LOW);
  analogWrite(PWMA_PIN, 0);
  analogWrite(PWMB_PIN, 0);
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(BIN1_PIN, LOW);
  digitalWrite(BIN2_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);
  motorRunning = false;
}

void startTest(char command) {
  stopMotors();
  const bool motorA = command == '1' || command == '2';
  const bool reverse = command == '2' || command == '4';
  digitalWrite(motorA ? AIN1_PIN : BIN1_PIN, reverse ? LOW : HIGH);
  digitalWrite(motorA ? AIN2_PIN : BIN2_PIN, reverse ? HIGH : LOW);
  analogWrite(motorA ? PWMA_PIN : PWMB_PIN, TEST_PWM);

  motorStarted = millis();
  motorRunning = true;
  digitalWrite(LED_BUILTIN, HIGH);
  digitalWrite(STBY_PIN, HIGH);
  Serial.print(F("Running motor "));
  Serial.print(motorA ? 'A' : 'B');
  Serial.println(reverse ? F(" direction 2, 400 ms.")
                         : F(" direction 1, 400 ms."));
}

void setup() {
  const uint8_t outputs[] = {STBY_PIN, PWMA_PIN, PWMB_PIN, AIN1_PIN,
                            AIN2_PIN, BIN1_PIN, BIN2_PIN, LED_BUILTIN};
  for (uint8_t i = 0; i < sizeof(outputs) / sizeof(outputs[0]); ++i) {
    digitalWrite(outputs[i], LOW);
    pinMode(outputs[i], OUTPUT);
  }
  stopMotors();
  Serial.begin(115200);
  Serial.println(F("\nMOTOR TEST READY -- motors OFF"));
  Serial.println(F("1/2: motor A directions; 3/4: motor B directions; s: stop."));
  Serial.println(F("Send ONE digit per test. Motors must be free to turn."));
}

void loop() {
  if (motorRunning && millis() - motorStarted >= TEST_TIME_MS) {
    stopMotors();
    Serial.println(F("Stopped."));
  }

  // Consume a bounded number of bytes so the time check cannot be starved.
  for (uint8_t i = 0; i < 16 && Serial.available(); ++i) {
    const char command = static_cast<char>(Serial.read());
    if (command == 's' || command == 'S') {
      stopMotors();
      Serial.println(F("Stopped."));
    } else if (!motorRunning && command >= '1' && command <= '4') {
      startTest(command);
    }
  }
}
