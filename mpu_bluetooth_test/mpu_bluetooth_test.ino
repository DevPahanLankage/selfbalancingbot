/*
  Arduino Uno: MPU6050 + receive-only HC-05/HC-06 test.
  Power from USB only. Leave batteries, buck converter and motors disconnected.

  MPU6050: VCC -> 3.3V, GND -> GND, SDA -> A4, SCL -> A5, AD0 -> GND.
  Bluetooth breakout: VCC -> 5V, GND -> GND, TXD -> D10.
  Leave Bluetooth RXD, EN and STATE disconnected. D11 stays unconnected.
  The Bluetooth 5V supply assumes the regulator-equipped breakout already wired.
  Driver STBY stays grounded for this test; all six motor control pins stay LOW.

  Serial Monitor: 115200 baud. Bluetooth UART: 9600 baud (usual default).
  Uses only the built-in Wire and SoftwareSerial libraries.
  This is a component test, not balancing code. Gyro readings are uncalibrated.
*/

#include <Wire.h>
#include <SoftwareSerial.h>

const unsigned long BLUETOOTH_BAUD = 9600;
SoftwareSerial bluetooth(10, 11);  // Arduino RX, unused TX

const uint8_t MOTOR_PINS[] = {5, 6, 7, 8, 9, 12};
uint8_t mpuAddress = 0x68;
bool mpuReady = false;
unsigned long lastMpuAttempt = 0;
unsigned long lastSample = 0;
unsigned long lastBluetoothByte = 0;
char bluetoothText[49];
uint8_t bluetoothLength = 0;

bool readRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddress, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool startMpu() {
  for (uint8_t address = 0x68; address <= 0x69; ++address) {
    mpuAddress = address;
    uint8_t identity = 0;
    if (!readRegisters(0x75, &identity, 1)) continue;
    if (identity != 0x68) {
      Serial.print(F("Unexpected MPU identity: 0x"));
      Serial.println(identity, HEX);
      continue;
    }

    if (!writeRegister(0x6B, 0x01) ||  // Wake; use gyro PLL clock
        !writeRegister(0x6C, 0x00) ||  // Enable all sensor axes
        !writeRegister(0x1A, 0x03) ||  // Enable low-pass filter
        !writeRegister(0x19, 0x09) ||  // 100 Hz sensor sample rate
        !writeRegister(0x1B, 0x00) ||  // Gyro range: +/-250 degrees/s
        !writeRegister(0x1C, 0x00)) {  // Accel range: +/-2 g
      continue;
    }

    Serial.print(F("MPU6050 OK at 0x"));
    Serial.println(mpuAddress, HEX);
    if (mpuAddress == 0x69) {
      Serial.println(F("AD0 appears HIGH; your planned wiring grounds it."));
    }
    return true;
  }
  Serial.println(F("MPU not ready. Check 3.3V/GND, SDA=A4, SCL=A5."));
  Serial.println(F("Retrying in 3 seconds; Bluetooth test still runs."));
  return false;
}

int16_t signedWord(const uint8_t *bytes) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[0]) << 8) |
                              bytes[1]);
}

void printMotion() {
  uint8_t data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) {
    Serial.println(F("MPU read failed. Retrying; Bluetooth test still runs."));
    mpuReady = false;
    lastMpuAttempt = millis();
    return;
  }

  Serial.print(F("ACC[g] X="));
  Serial.print(signedWord(data) / 16384.0f, 2);
  Serial.print(F(" Y="));
  Serial.print(signedWord(data + 2) / 16384.0f, 2);
  Serial.print(F(" Z="));
  Serial.print(signedWord(data + 4) / 16384.0f, 2);
  // Bytes 6 and 7 contain temperature, which this test skips.
  Serial.print(F(" | GYRO[deg/s] X="));
  Serial.print(signedWord(data + 8) / 131.0f, 1);
  Serial.print(F(" Y="));
  Serial.print(signedWord(data + 10) / 131.0f, 1);
  Serial.print(F(" Z="));
  Serial.println(signedWord(data + 12) / 131.0f, 1);
}

void flushBluetoothText() {
  if (bluetoothLength == 0) return;
  bluetoothText[bluetoothLength] = '\0';
  Serial.print(F("BT RX: "));
  Serial.println(bluetoothText);
  bluetoothLength = 0;
}

void pollBluetooth() {
  while (bluetooth.available()) {
    const uint8_t received = bluetooth.read();
    lastBluetoothByte = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));

    if (received == '\r' || received == '\n') {
      flushBluetoothText();
    } else if (received >= 32 && received <= 126) {
      bluetoothText[bluetoothLength++] = static_cast<char>(received);
      if (bluetoothLength == sizeof(bluetoothText) - 1) flushBluetoothText();
    } else {
      flushBluetoothText();
      Serial.print(F("BT RX byte: 0x"));
      if (received < 16) Serial.print('0');
      Serial.println(received, HEX);
    }
  }

  if (bluetoothLength > 0 && millis() - lastBluetoothByte >= 150) {
    flushBluetoothText();  // Also handles apps that send no line ending.
  }
  if (bluetooth.overflow()) {
    Serial.println(F("BT buffer overflow: send a short message more slowly."));
  }
}

void setup() {
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS) / sizeof(MOTOR_PINS[0]); ++i) {
    digitalWrite(MOTOR_PINS[i], LOW);
    pinMode(MOTOR_PINS[i], OUTPUT);
  }
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  bluetooth.begin(BLUETOOTH_BAUD);
  Wire.begin();
  Wire.setClock(100000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(25000, true);  // A bad I2C connection must not hang forever.
#endif
  delay(200);

  Serial.println(F("\nUNO MPU + BLUETOOTH TEST -- MOTORS DISABLED"));
  Serial.println(F("USB power only. Serial Monitor = 115200 baud."));
  Serial.print(F("Bluetooth UART baud = "));
  Serial.println(BLUETOOTH_BAUD);
  Serial.println(F("Send hello from your phone; look here for BT RX: hello."));
  Serial.println(F("RX-only wiring: no reply will be sent to your phone."));
  mpuReady = startMpu();
  lastMpuAttempt = millis();
  lastSample = millis();
}

void loop() {
  pollBluetooth();
  const unsigned long now = millis();

  if (!mpuReady && now - lastMpuAttempt >= 3000) {
    mpuReady = startMpu();
    lastMpuAttempt = millis();
    lastSample = millis();
  }

  if (mpuReady && now - lastSample >= 500) {
    lastSample = now;
    printMotion();
  }
  pollBluetooth();
}
