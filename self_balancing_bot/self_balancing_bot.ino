/*
  Self-balancing robot firmware -- Arduino Uno / MPU6050 / TB6612FNG / HC-06.
  Read README.md before powered tests. PID gains and direction signs need tuning
  on the assembled chassis; the defaults have NOT been validated on this robot.

  MPU: SDA=A4, SCL=A5, AD0=GND, existing VCC=3.3V and common GND.
  Driver: STBY=D4, PWMA=D5, PWMB=D6, AIN1=D7, AIN2=D8, BIN1=D9, BIN2=D12.
  Motor A=left (AO1/AO2), B=right (BO1/BO2). Driver VCC=5V, VM=motor supply.
  Bluetooth: module TXD -> D10; RXD stays disconnected. D11 is unused TX.
  USB Serial=115200; Bluetooth UART=9600. Only built-in libraries are used.

  Hold the ASSEMBLED robot upright and still for startup calibration (~3 s).
  It stays DISARMED afterwards. Commands work over USB or phone -> Bluetooth:
    ARM, STOP (or immediate !), HOLD, F, B, L, R, CAL, STATUS.
  Use newline-terminated commands, or one command followed by 50 ms of silence.
  Motion commands expire after 500 ms; HOLD resumes balancing without motion.
  USB only, while disarmed: KP=18, KI=0, KD=0.8, TRIM=0 (RAM only).
  A fall, invalid sensor read or missed control deadline latches FAULT; recover
  upright with CAL, wait for READY, then ARM. It never rearms automatically.
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

// Requires the Wire timeout API in a current Arduino AVR Boards core.

// ---------- Settings to check on the assembled robot ----------
const bool TILT_ABOUT_X = false;  // false: gyro Y, atan2(-accel X, accel Z).
const int8_t SENSOR_SIGN = 1;    // Change both angle/rate signs together.
const int8_t LEFT_DIRECTION = 1;
const int8_t RIGHT_DIRECTION = -1;  // Typical mirrored motor mounting.
const int8_t OUTPUT_SIGN = 1;    // Flip if BOTH wheels drive away from a fall.
const uint8_t MAX_PWM = 150;     // Starting cap, NOT a motor current limiter.
const uint8_t MIN_PWM = 0;       // Optional deadband compensation; tune later.
static_assert(MIN_PWM <= MAX_PWM, "MIN_PWM must not exceed MAX_PWM");
static_assert(SENSOR_SIGN == 1 || SENSOR_SIGN == -1, "SENSOR_SIGN must be +/-1");
static_assert(LEFT_DIRECTION == 1 || LEFT_DIRECTION == -1, "Left direction must be +/-1");
static_assert(RIGHT_DIRECTION == 1 || RIGHT_DIRECTION == -1, "Right direction must be +/-1");
static_assert(OUTPUT_SIGN == 1 || OUTPUT_SIGN == -1, "OUTPUT_SIGN must be +/-1");
float kp = 18.0f, ki = 0.0f, kd = 0.8f;
float balanceTrim = 0.0f;        // Degrees relative to calibrated upright.

const uint8_t STBY = 4, PWMA = 5, PWMB = 6;
const uint8_t AIN1 = 7, AIN2 = 8, BIN1 = 9, BIN2 = 12;
const uint32_t CONTROL_US = 5000;       // Nominal 200 Hz.
const uint32_t MAX_CONTROL_GAP_US = 20000;
const uint16_t CALIBRATION_SAMPLES = 600;
const uint16_t MOTION_TIMEOUT_MS = 500;
const float FILTER_TAU = 0.25f;        // Complementary filter time constant.
const float FALL_DEGREES = 30.0f;
const float ARM_DEGREES = 5.0f;
const float MOVE_LEAN = 2.0f;          // Small starting movement setpoint.
const float TURN_PWM = 20.0f;

SoftwareSerial bluetooth(10, 11);
enum RobotState { CALIBRATING, READY, ARMED, FAULT };
RobotState state = FAULT;
bool imuOnline = false, calibrated = false, uprightTracking = false;
uint8_t imuAddress = 0x68;
float sensorAngle = 0, crossAngle = 0, sensorRate = 0, accelerationG = 1;
float angle = 0, uprightReference = 0, gyroBias = 0, pitchRate = 0;
float integralTerm = 0, requestedLean = 0, requestedTurn = 0, activeLean = 0;
int16_t leftOutput = 0, rightOutput = 0;
uint32_t lastControlUs = 0, lastSensorUs = 0, uprightSinceMs = 0;
uint32_t lastMotionMs = 0, lastTelemetryMs = 0;
uint16_t calibrationCount = 0;
float meanAngle = 0, angleM2 = 0, meanRate = 0, rateM2 = 0;

struct CommandBuffer {
  char text[32];
  uint8_t length;
  bool discard;
  uint32_t lastByteMs;
};
CommandBuffer usbCommand = {}, btCommand = {};

float limitValue(float value, float low, float high) {
  return value < low ? low : (value > high ? high : value);
}

float wrapAngle(float value) {
  while (value > 180.0f) value -= 360.0f;
  while (value < -180.0f) value += 360.0f;
  return value;
}

void motorsOff() {
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  digitalWrite(LED_BUILTIN, LOW);
  leftOutput = rightOutput = 0;
}

void clearController() {
  integralTerm = requestedLean = requestedTurn = activeLean = 0;
  uprightTracking = false;
}

void stopRobot() {
  motorsOff();
  clearController();
  if (state != FAULT) state = calibrated ? READY : FAULT;
  Serial.println(F("STOPPED; motors disabled."));
}

void latchFault(const __FlashStringHelper *reason) {
  motorsOff();
  clearController();
  calibrated = false;
  state = FAULT;
  Serial.print(F("FAULT: ")); Serial.println(reason);
  Serial.println(F("Hold upright and still, then send CAL to recover."));
}

bool readRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddress, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return !Wire.getWireTimeoutFlag();
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(imuAddress);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
}

bool initializeImu() {
  for (uint8_t address = 0x68; address <= 0x69; ++address) {
    imuAddress = address;
    uint8_t identity = 0;
    if (!readRegisters(0x75, &identity, 1) || identity != 0x68) continue;
    if (!writeRegister(0x6B, 0x80)) return false;  // Device reset.
    delay(100);
    if (!writeRegister(0x6B, 0x01) ||  // Wake, gyro PLL clock.
        !writeRegister(0x6C, 0x00) ||  // All sensor axes enabled.
        !writeRegister(0x1A, 0x03) ||  // Gyro ~42 Hz low-pass filter.
        !writeRegister(0x19, 0x04) ||  // 1 kHz / (1+4) = 200 Hz.
        !writeRegister(0x1B, 0x08) ||  // +/-500 deg/s: 65.5 counts/(deg/s).
        !writeRegister(0x1C, 0x00)) return false;  // +/-2 g: 16384 counts/g.
    delay(100);
    return true;
  }
  return false;
}

int16_t signedWord(const uint8_t *bytes) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

bool readMotion() {
  uint8_t data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;
  const float ax = signedWord(data) / 16384.0f;
  const float ay = signedWord(data + 2) / 16384.0f;
  const float az = signedWord(data + 4) / 16384.0f;
  accelerationG = sqrtf(ax * ax + ay * ay + az * az);
  // Reject disconnected/stuck-zero readings. Dynamic acceleration is otherwise
  // permitted; it is not an angle reference when far from 1 g.
  if (!isfinite(accelerationG) || accelerationG < 0.05f) return false;
  const float aboutX = atan2f(ay, az) * RAD_TO_DEG;
  const float aboutY = atan2f(-ax, az) * RAD_TO_DEG;
  sensorAngle = SENSOR_SIGN * (TILT_ABOUT_X ? aboutX : aboutY);
  crossAngle = TILT_ABOUT_X ? aboutY : aboutX;
  sensorRate = SENSOR_SIGN * signedWord(data + (TILT_ABOUT_X ? 8 : 10)) / 65.5f;
  return isfinite(sensorAngle) && isfinite(sensorRate);
}

void beginCalibration() {
  motorsOff();
  clearController();
  calibrated = false;
  state = CALIBRATING;
  calibrationCount = 0;
  meanAngle = angleM2 = meanRate = rateM2 = 0;
  Serial.println(F("CAL: hold assembled robot upright and STILL for 3 seconds."));
  imuOnline = initializeImu();
  lastControlUs = micros();
  if (!imuOnline) latchFault(F("MPU6050 not responding at 0x68/0x69."));
}

void calibrationStep() {
  if (fabsf(sensorAngle) > 15.0f || fabsf(crossAngle) > 15.0f ||
      accelerationG < 0.8f || accelerationG > 1.2f) {
    latchFault(F("Calibration moved or mounting is not Z-up/upright."));
    return;
  }
  ++calibrationCount;
  float delta = sensorAngle - meanAngle;
  meanAngle += delta / calibrationCount;
  angleM2 += delta * (sensorAngle - meanAngle);
  delta = sensorRate - meanRate;
  meanRate += delta / calibrationCount;
  rateM2 += delta * (sensorRate - meanRate);
  if (calibrationCount < CALIBRATION_SAMPLES) return;

  if (angleM2 / (calibrationCount - 1) > 0.64f ||
      rateM2 / (calibrationCount - 1) > 4.0f || fabsf(meanRate) > 20.0f) {
    latchFault(F("Too much motion during calibration."));
    return;
  }
  uprightReference = meanAngle;
  gyroBias = meanRate;
  angle = 0;
  calibrated = true;
  state = READY;
  Serial.println(F("READY -- motors OFF. Check tilt/directions before ARM."));
}

int16_t pwmFor(float command, int8_t direction) {
  float magnitude = fabsf(command);
  if (magnitude < 0.5f) return 0;
  magnitude = limitValue(magnitude, MIN_PWM, MAX_PWM);
  return static_cast<int16_t>(lroundf(magnitude)) *
         (command >= 0 ? direction : -direction);
}

void writeMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t command) {
  analogWrite(pwmPin, 0);
  digitalWrite(in1, command > 0 ? HIGH : LOW);
  digitalWrite(in2, command < 0 ? HIGH : LOW);
  analogWrite(pwmPin, command < 0 ? -command : command);
}

void balanceStep(float dt) {
  if (millis() - lastMotionMs >= MOTION_TIMEOUT_MS) {
    requestedLean = requestedTurn = 0;
  }
  // Slew the movement target to avoid a step in the balance setpoint.
  activeLean += limitValue(requestedLean - activeLean, -10.0f * dt, 10.0f * dt);
  const float error = angle - (balanceTrim + activeLean);
  const float proposedIntegral = limitValue(integralTerm + ki * error * dt,
                                          -40.0f, 40.0f);
  const float pd = kp * error + kd * pitchRate;  // D on gyro measurement.
  const float proposedOutput = pd + proposedIntegral;
  if (fabsf(proposedOutput) <= MAX_PWM ||
      (proposedOutput > MAX_PWM && error < 0) ||
      (proposedOutput < -MAX_PWM && error > 0)) integralTerm = proposedIntegral;
  const float drive = OUTPUT_SIGN * limitValue(pd + integralTerm, -MAX_PWM, MAX_PWM);
  const float headroom = MAX_PWM - fabsf(drive);
  const float turn = limitValue(requestedTurn, -headroom, headroom);
  leftOutput = pwmFor(drive + turn, LEFT_DIRECTION);
  rightOutput = pwmFor(drive - turn, RIGHT_DIRECTION);
  if (leftOutput == 0 && rightOutput == 0) {
    motorsOff();
    return;
  }
  digitalWrite(STBY, LOW);
  writeMotor(PWMA, AIN1, AIN2, leftOutput);
  writeMotor(PWMB, BIN1, BIN2, rightOutput);
  digitalWrite(STBY, HIGH);
  digitalWrite(LED_BUILTIN, HIGH);
}

void controlTick(uint32_t now) {
  const uint32_t elapsed = now - lastControlUs;
  if (elapsed < CONTROL_US) return;
  lastControlUs = now;
  if (state == FAULT || !imuOnline) return;
  if (state == ARMED && elapsed > MAX_CONTROL_GAP_US) {
    latchFault(F("Control deadline missed."));
    return;
  }
  if (!readMotion()) {
    latchFault(F("Sensor read failed/invalid. Check I2C wiring."));
    return;
  }
  lastSensorUs = micros();
  if (state == CALIBRATING) {
    calibrationStep();
    return;
  }

  const float dt = elapsed * 0.000001f;
  pitchRate = sensorRate - gyroBias;
  angle = wrapAngle(angle + pitchRate * dt);
  if (accelerationG >= 0.75f && accelerationG <= 1.25f) {
    const float accelerometerAngle = wrapAngle(sensorAngle - uprightReference);
    const float alpha = FILTER_TAU / (FILTER_TAU + dt);
    angle = wrapAngle(angle + (1.0f - alpha) * wrapAngle(accelerometerAngle - angle));
  }
  if (!isfinite(angle) || !isfinite(pitchRate)) {
    latchFault(F("Invalid angle estimate."));
    return;
  }

  const bool gravityPlausible = accelerationG >= 0.75f && accelerationG <= 1.25f;
  const bool upright = fabsf(angle) <= ARM_DEGREES && fabsf(pitchRate) <= 8.0f &&
                       fabsf(crossAngle) <= 15.0f && gravityPlausible &&
                       fabsf(wrapAngle(sensorAngle - uprightReference)) <= ARM_DEGREES;
  if (!upright) uprightTracking = false;
  else if (!uprightTracking) { uprightTracking = true; uprightSinceMs = millis(); }

  if (state == ARMED) {
    if (fabsf(angle) > FALL_DEGREES ||
        (gravityPlausible && (fabsf(crossAngle) > 45.0f ||
         fabsf(wrapAngle(sensorAngle - uprightReference)) > 55.0f))) {
      latchFault(F("Fall detected."));
      return;
    }
    balanceStep(dt);
  }
}

void printStatus() {
  if (state == ARMED) { lastTelemetryMs = millis() - 200; return; }
  Serial.print(F("State: "));
  Serial.println(state == READY ? F("READY") :
                 state == CALIBRATING ? F("CALIBRATING") : F("FAULT"));
  Serial.print(F("KP=")); Serial.print(kp, 3);
  Serial.print(F(" KI=")); Serial.print(ki, 3);
  Serial.print(F(" KD=")); Serial.print(kd, 3);
  Serial.print(F(" TRIM=")); Serial.println(balanceTrim, 2);
}

bool applySetting(const char *command) {
  const char *equals = strchr(command, '=');
  if (!equals) return false;
  char *end = 0;
  const float value = strtod(equals + 1, &end);
  if (end == equals + 1 || *end != '\0' || !isfinite(value)) return false;
  if (!strncmp(command, "KP=", 3) && value >= 0 && value <= 100) kp = value;
  else if (!strncmp(command, "KI=", 3) && value >= 0 && value <= 200) ki = value;
  else if (!strncmp(command, "KD=", 3) && value >= 0 && value <= 10) kd = value;
  else if (!strncmp(command, "TRIM=", 5) && fabsf(value) <= 5) balanceTrim = value;
  else return false;
  integralTerm = 0;
  return true;
}

void handleCommand(const char *command, bool fromBluetooth) {
  if (!strcmp(command, "STOP")) { stopRobot(); return; }
  if (!strcmp(command, "ARM")) {
    if (state != READY || !calibrated || !uprightTracking ||
        millis() - uprightSinceMs < 500 || micros() - lastSensorUs > CONTROL_US * 2) {
      if (state != ARMED) Serial.println(F("ARM refused: need READY and upright/still for 0.5 s."));
      return;
    }
    integralTerm = requestedLean = requestedTurn = activeLean = 0;
    lastMotionMs = millis();
    state = ARMED;
    if (Serial.availableForWrite() >= 8) Serial.println(F("ARMED"));
    return;
  }
  if (!strcmp(command, "CAL")) {
    if (state != ARMED) beginCalibration();
    return;
  }
  if (!strcmp(command, "STATUS") || !strcmp(command, "?")) { printStatus(); return; }
  if (state == ARMED) {
    float lean = 0, turn = 0;
    if (!strcmp(command, "F")) lean = MOVE_LEAN;
    else if (!strcmp(command, "B")) lean = -MOVE_LEAN;
    else if (!strcmp(command, "L")) turn = -TURN_PWM;
    else if (!strcmp(command, "R")) turn = TURN_PWM;
    else if (strcmp(command, "HOLD")) return;
    requestedLean = lean; requestedTurn = turn; lastMotionMs = millis();
    return;
  }
  if (!fromBluetooth && state != CALIBRATING && applySetting(command)) printStatus();
}

void finishCommand(CommandBuffer &buffer, bool fromBluetooth) {
  if (buffer.length && !buffer.discard) {
    buffer.text[buffer.length] = '\0';
    handleCommand(buffer.text, fromBluetooth);
  }
  buffer.length = 0;
  buffer.discard = false;
}

void pollCommands(Stream &port, CommandBuffer &buffer, bool fromBluetooth) {
  // Bound work per loop so incoming serial traffic cannot starve control.
  for (uint8_t count = 0; count < 8 && port.available(); ++count) {
    const char incoming = static_cast<char>(port.read());
    buffer.lastByteMs = millis();
    if (incoming == '!') {
      stopRobot();
      buffer.length = 0; buffer.discard = true;
    } else if (incoming == '\r' || incoming == '\n') {
      finishCommand(buffer, fromBluetooth);
    } else if (!buffer.discard) {
      if (incoming < 32 || incoming > 126 || buffer.length >= sizeof(buffer.text) - 1) {
        buffer.discard = true;
      } else {
        buffer.text[buffer.length++] = incoming >= 'a' && incoming <= 'z'
                                      ? incoming - 'a' + 'A' : incoming;
      }
    }
  }
  // Never split an overflowing/queued frame into a new executable command.
  if (!port.available() && (buffer.length || buffer.discard) &&
      millis() - buffer.lastByteMs >= 50) finishCommand(buffer, fromBluetooth);
}

void telemetry() {
  if (millis() - lastTelemetryMs < 200 || state == CALIBRATING) return;
  lastTelemetryMs = millis();
  char line[64];
  const char code = state == ARMED ? 'A' : state == READY ? 'R' : 'F';
  const int length = snprintf(line, sizeof(line), "S=%c A=%d G=%d L=%d R=%d\n",
    code, static_cast<int>(angle * 100), static_cast<int>(pitchRate * 10),
    static_cast<int>(leftOutput), static_cast<int>(rightOutput));
  if (length > 0 && length < static_cast<int>(sizeof(line)) &&
      Serial.availableForWrite() >= length) Serial.write(line, length);
}

void setup() {
  const uint8_t pins[] = {STBY, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2, LED_BUILTIN};
  for (uint8_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
    digitalWrite(pins[i], LOW); pinMode(pins[i], OUTPUT);
  }
  motorsOff();
  Serial.begin(115200);
  bluetooth.begin(9600);
  Wire.begin(); Wire.setClock(100000); Wire.setWireTimeout(3000, true);
  Serial.println(F("BALANCE BOT -- startup DISARMED. Serial Monitor 115200."));
  Serial.println(F("ARM / STOP / HOLD / F / B / L / R / CAL / STATUS; ! = stop."));
  beginCalibration();
}

void loop() {
  // Service control before and after a bounded amount of command processing.
  controlTick(micros());
  pollCommands(Serial, usbCommand, false);
  pollCommands(bluetooth, btCommand, true);
  if (bluetooth.overflow()) {
    btCommand.length = 0; btCommand.discard = true;
    if (state == ARMED) latchFault(F("Bluetooth receive buffer overflow."));
  }
  controlTick(micros());
  telemetry();
}
