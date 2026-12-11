# Firmware behavior tests

`firmware_test.cpp` includes the actual `self_balancing_bot.ino` with small Arduino,
Wire and SoftwareSerial stubs. No second implementation of the controller is used.
The simulated MPU provides register bytes for controlled gravity and angular-rate
inputs. Simulated pin writes and firmware states are checked after commands and
faults.

From the repository root, compile with a C++11 host compiler. This was tested with
Zig 0.13.0's C++ compiler on Windows:

```powershell
zig c++ -std=c++11 -Wall -Wextra -Werror -I tests/stubs tests/firmware_test.cpp -o "$env:TEMP/selfbalancingbot-firmware-tests.exe"
& "$env:TEMP/selfbalancingbot-firmware-tests.exe"
```

The compiler is a development-only dependency; the Arduino sketch uses only its
built-in libraries. In this workspace the test compiler was installed in a
temporary tools directory; no compiler or test binary is part of the sketch ZIP.

AVR build:

```powershell
arduino-cli compile --fqbn arduino:avr:uno --warnings all self_balancing_bot
```

All ten test groups passed. They cover startup/calibration and arming, motor
correction/signs and output cap, Bluetooth framing and movement timeout, invalid
frames and buffer overflow, pitch/side falls and explicit recovery, control-gap
and sensor faults, calibration motion/mounting rejection, tuning limits, saturation
anti-windup and steering priority, telemetry backpressure and timer/angle wrap.

These tests do not emulate AVR interrupt timing, a real I2C electrical bus, motor
current or mechanical dynamics. Physical balancing and PID gains remain unverified.
