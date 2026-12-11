// Runs the actual sketch with simulated pins, time, serial ports and MPU data.
// This verifies firmware behavior, not mechanical stability or AVR timing.
#include "stubs/Arduino.h"
#include "../self_balancing_bot/self_balancing_bot.ino"
#include <iostream>
#include <stdexcept>

#define REQUIRE(condition) do { if (!(condition)) throw std::runtime_error( \
  "Line " + std::to_string(__LINE__) + ": " #condition); } while (0)

static void putWord(unsigned offset, int16_t value) {
  Wire.sample[offset] = static_cast<uint16_t>(value) >> 8;
  Wire.sample[offset + 1] = static_cast<uint16_t>(value) & 0xFF;
}

static void pose(float pitch = 0, float roll = 0, float gyroY = 2) {
  const float p = pitch / RAD_TO_DEG, r = roll / RAD_TO_DEG;
  putWord(0, lroundf(-sinf(p) * cosf(r) * 16384));
  putWord(2, lroundf(sinf(r) * 16384));
  putWord(4, lroundf(cosf(p) * cosf(r) * 16384));
  putWord(8, 0); putWord(10, lroundf(gyroY * 65.5f)); putWord(12, 0);
}

static void ticks(unsigned count = 1) {
  while (count--) { simulatedTimeUs += CONTROL_US; loop(); }
}

static void command(const char *text, bool phone = false) {
  (phone ? static_cast<Stream &>(bluetooth) : Serial).enqueue(text);
  // Commands can exceed the per-loop 8-byte input budget.
  for (int i = 0; i < 8; ++i) loop();
}

static void boot() {
  Wire = TwoWire();
  Serial.rx.clear(); bluetooth.rx.clear(); bluetooth.overflowFlag = false;
  Serial.txSpace = 64;
  usbCommand = CommandBuffer(); btCommand = CommandBuffer();
  kp = 18; ki = 0; kd = 0.8f; balanceTrim = 0;
  pose(); setup();
  REQUIRE(state == CALIBRATING && pinLevels[STBY] == LOW);
}

static void ready() {
  boot(); ticks(CALIBRATION_SAMPLES);
  REQUIRE(state == READY && calibrated);
  REQUIRE(fabsf(gyroBias - 2) < 0.02f);
  REQUIRE(pinLevels[STBY] == LOW && pwmValues[PWMA] == 0 && pwmValues[PWMB] == 0);
}

static void arm() {
  ticks(110); command("ARM\n"); REQUIRE(state == ARMED);
}

int main() {
  try {
    // Startup, calibration, explicit arming and the stationary dwell.
    boot(); command("ARM\n"); REQUIRE(state == CALIBRATING);
    ticks(CALIBRATION_SAMPLES); command("ARM\n"); REQUIRE(state == READY);
    arm(); REQUIRE(fabsf(pitchRate) < 0.02f);
    std::cout << "PASS startup/calibration/arm interlocks\n";

    // Actual control output, polarity convention, limits, immediate stop.
    pose(2, 0, 22); ticks();
    REQUIRE(pinLevels[STBY] == HIGH && leftOutput > 0 && rightOutput < 0);
    REQUIRE(abs(leftOutput) <= MAX_PWM && abs(rightOutput) <= MAX_PWM);
    command("!ARM\n");
    REQUIRE(state == READY && pinLevels[STBY] == LOW);
    REQUIRE(pwmValues[PWMA] == 0 && pwmValues[PWMB] == 0);
    std::cout << "PASS motor correction/signs/output cap/immediate stop\n";

    // Both framed and idle-terminated Bluetooth commands; deadman behavior.
    ready(); arm(); command("F\n", true);
    REQUIRE(requestedLean == MOVE_LEAN);
    ticks(90); REQUIRE(requestedLean == MOVE_LEAN);
    ticks(20); REQUIRE(requestedLean == 0 && requestedTurn == 0 && state == ARMED);
    command("R", true); ticks(11); REQUIRE(requestedTurn == TURN_PWM);
    command("HOLD\n", true); REQUIRE(requestedTurn == 0 && state == ARMED);
    command("STOP\n", true); REQUIRE(state == READY && pinLevels[STBY] == LOW);
    std::cout << "PASS Bluetooth framing/motion timeout/HOLD/STOP\n";

    // Invalid and overflowed frames must not become executable ARM commands.
    ticks(110); command("HELLOARM\n"); REQUIRE(state == READY);
    command("123456789012345678901234567890123456789ARM\n");
    REQUIRE(state == READY);
    command("ARM\n"); REQUIRE(state == ARMED);
    bluetooth.overflowFlag = true; loop();
    REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    std::cout << "PASS invalid frames/Bluetooth overflow shutdown\n";

    // Falls latch off and require calibration, not merely a fresh ARM.
    ready(); arm(); pose(60); ticks();
    REQUIRE(state == FAULT && !calibrated && pinLevels[STBY] == LOW);
    pose(); ticks(150); command("ARM\n"); REQUIRE(state == FAULT);
    command("CAL\n"); ticks(CALIBRATION_SAMPLES);
    REQUIRE(state == READY); arm();
    pose(0, 60); ticks(); REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    std::cout << "PASS pitch/side fall shutdown and explicit recovery\n";

    // Missed schedule, failed/invalid/timeout sensor reads.
    ready(); arm(); simulatedTimeUs += 25000; loop();
    REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    ready(); arm(); Wire.fail = true; ticks();
    REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    ready(); arm(); Wire.injectTimeout = true; ticks();
    REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    ready(); arm(); for (uint8_t &byte : Wire.sample) byte = 0; ticks();
    REQUIRE(state == FAULT && pinLevels[STBY] == LOW);
    std::cout << "PASS timing/I2C failure/timeout/invalid-data shutdown\n";

    // Calibration rejects motion and wrong sensor mounting.
    boot(); ticks(300); pose(3); ticks(300);
    REQUIRE(state == FAULT && !calibrated);
    boot(); pose(0, 30); ticks(); REQUIRE(state == FAULT);
    std::cout << "PASS motion/mounting calibration rejection\n";

    // Settings must be finite, bounded, USB-only and disarmed-only.
    ready(); command("KP=21.5\n"); REQUIRE(kp == 21.5f);
    command("KP=40\n", true); REQUIRE(kp == 21.5f);
    command("KP=NAN\n"); REQUIRE(kp == 21.5f);
    command("KP=999\n"); REQUIRE(kp == 21.5f);
    command("TRIM=6\n"); REQUIRE(balanceTrim == 0);
    arm(); command("KP=40\n"); REQUIRE(kp == 21.5f);
    std::cout << "PASS tuning bounds/source/state restrictions\n";

    // Integral windup and steering may not exceed the configured output cap.
    angle = 20; pitchRate = 0; kp = 18; ki = 100; kd = 0;
    integralTerm = 0; requestedTurn = TURN_PWM; lastMotionMs = millis();
    for (int i = 0; i < 2000; ++i) balanceStep(0.005f);
    REQUIRE(fabsf(integralTerm) < 0.001f);
    REQUIRE(leftOutput == MAX_PWM && rightOutput == -MAX_PWM);
    std::cout << "PASS saturation anti-windup/balance steering priority\n";

    // USB backpressure must not block the control path; micros wraps safely.
    ready(); arm(); Serial.txSpace = 0;
    const unsigned previousWrites = Serial.writes; ticks(100);
    REQUIRE(state == ARMED && Serial.writes == previousWrites);
    simulatedTimeUs = (uint64_t(1) << 32) - 20000;
    lastControlUs = micros(); lastSensorUs = micros(); ticks(100);
    REQUIRE(state == ARMED);
    REQUIRE(fabsf(wrapAngle(181) + 179) < 0.01f);
    REQUIRE(fabsf(wrapAngle(-181) - 179) < 0.01f);
    std::cout << "PASS telemetry backpressure/micros rollover/angle wrap\n";
    std::cout << "All firmware behavior checks passed.\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
