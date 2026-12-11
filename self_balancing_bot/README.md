# Arduino Uno self-balancing robot

Complete balancing firmware for the hardware tested in this project. This
implements sensor calibration, tilt estimation, a nominal 200 Hz PID loop,
two-motor output, and receive-only Bluetooth control. The gains and mounting
directions are starting values: **physical balancing has not been validated**.
The frame and wheels must be assembled before balancing tests.

## Wiring

All grounds must be connected together. Arduino pin names below are different
from breadboard coordinates such as D11.

| Signal | Connection |
| --- | --- |
| MPU6050 VCC / GND | Existing Arduino 3.3V / GND wiring |
| MPU6050 SDA / SCL | Arduino A4 / A5 |
| MPU6050 AD0 | GND; INT, XDA and XCL unused |
| Bluetooth breakout VCC / GND | Existing Arduino 5V / GND wiring |
| Bluetooth TXD | Arduino D10 |
| Bluetooth RXD / EN / STATE | Leave disconnected |
| Arduino D11 | Leave unconnected; unused SoftwareSerial TX |
| Driver VCC | Arduino 5V, existing A30/E30 to C25 wiring |
| Driver logic GND | Common GND, existing A31/E31 to C26 wiring |
| Driver STBY | A32, then E32 to Arduino D4 |
| Driver PWMA | A33, then E33 to Arduino D5 |
| Driver AIN1 / AIN2 | Arduino D7 / D8 |
| Driver PWMB | Arduino D6 |
| Driver BIN1 / BIN2 | Arduino D9 / D12 |
| Left motor red / black | Driver AO1 / AO2 |
| Right motor red / black | Driver BO1 / BO2 |
| Battery-holder red / black | Driver VM / power GND |

**Remove the old E32-to-C31 jumper.** STBY must not remain connected to GND.
Route battery-to-driver motor current directly through secure connections.
Battery positive goes to VM, never to driver VCC or Arduino 5V. For the tested
power arrangement, USB powers the electronics, the two-cell holder powers the
motors, and the buck converter stays disconnected. Standalone electronics power
requires a separately verified regulator setup; this firmware does not configure
the buck converter, charge cells, or provide battery discharge protection.

The receipt identifies 12V, 200 RPM, 25GA-370 motors. Free-running tests succeeded,
but motor stall current, loaded driver temperature and the cells' usable capacity
have not been verified. The 150 PWM cap is **not** current limiting. Balancing
ability also depends on the available torque, wheels, chassis mass and batteries.

## Upload and mounting

1. Open `self_balancing_bot.ino` inside this folder in Arduino IDE. Select the
   classic Arduino Uno and its port. No additional libraries are required.
2. Disconnect motor battery power during upload. Open Serial Monitor at 115200.
3. Mount the MPU rigidly to the frame: its Z axis points upward, its X axis points
   along the travel direction, and its Y axis is parallel to the wheel axle.
   The default pitch uses gyro Y and `atan2(-ax, az)`.
4. Hold the assembled robot in its intended upright position, completely still,
   while startup calibration takes 600 samples over about 3 seconds. It also
   rejects movement and mounting more than 15 degrees from the expected pose.
5. `READY` means calibration succeeded and motors remain disabled. Calibration
   sets the upright reference and removes the selected gyro's stationary bias.
   It does not tune the controller or identify motor polarity.

For an MPU rotated 90 degrees in its own plane, set `TILT_ABOUT_X=true` and check
the tilt response. This selects gyro X and `atan2(ay, az)` instead. `SENSOR_SIGN`
changes the selected angle and gyro signs together. A vertical or inverted sensor
installation is not supported by these two simple mounting presets.

## Verify directions before trying to balance

Keep the robot supported, with the wheels free and your hand clear of them.
After READY, hold it upright and still for at least half a second, then send ARM.
Tilt forward slightly: both wheels must move in the direction that would move
the wheel contact points underneath the falling body. STOP immediately if wrong.

- If the wheels propel opposite directions, change the incorrect motor's
  `LEFT_DIRECTION` or `RIGHT_DIRECTION` sign. The default `+1/-1` assumes mirrored
  motor mounting; it is not established by the earlier bare-motor tests.
- If both wheels move away from the fall, change `OUTPUT_SIGN`.
- Confirm backward tilt produces the opposite correction too.

Do not try a free-standing test until this correction direction is right. STOP
and disarm before changing wiring or configuration. Reuploading restarts
calibration and always leaves the motors disabled.

## Commands

USB and Bluetooth use the same case-insensitive command words. Send a newline,
or send one complete command and leave at least 50 ms before the next command.
Overlong/invalid frames are discarded. Do not send arbitrary text or a stream of
concatenated commands without separators. An exclamation mark stops immediately.

| Command | Effect |
| --- | --- |
| `ARM` | Enables balancing only from READY after 0.5 s upright/still |
| `STOP` or `!` | Disables motors; does not try to stay upright |
| `HOLD` | Cancels movement and continues balancing |
| `F` / `B` | Requests a small forward/backward lean |
| `L` / `R` | Requests a small steering difference |
| `CAL` | Reinitializes sensor and calibrates; accepted only when disarmed |
| `STATUS` or `?` | Shows state/settings, or a telemetry line while armed |

Movement commands expire after 500 ms. Send them about every 100-200 ms while
holding a movement button, then send HOLD on release. No encoder feedback is
available, so these are lean/steering requests rather than regulated speeds.

Bluetooth is UART 9600 baud using module TXD to Uno D10. Pair/connect using the
module's existing phone setup. The phone sends commands only; it receives no
acknowledgements because Bluetooth RXD is disconnected. Diagnostics go to USB.
Software cannot identify a Bluetooth disconnection using these three wires:
movement expires on silence, but balancing continues until STOP or a fault.

## Tuning

Defaults: `KP=18`, `KI=0`, `KD=0.8`, `TRIM=0`, `MAX_PWM=150`, `MIN_PWM=0`.
They are not measured gains for this chassis and do not guarantee a first-try
balance. Begin with supported tests and tune on the assembled robot.

USB commands while disarmed can change `KP=...`, `KI=...`, `KD=...`, `TRIM=...`.
Accepted ranges are KP 0-100, KI 0-200, KD 0-10 and TRIM -5 to +5 degrees. Changes
are kept in RAM only: copy successful values into the top of the sketch and
reupload to retain them. Bluetooth tuning and tuning while armed are ignored.

After verifying sensor and wheel signs, tune proportional response and damping
with KI initially zero. Adjust TRIM for the actual balance position. Add integral
only if required; anti-windup bounds its contribution. Raise the output cap or
add deadband compensation only after checking driver/motor suitability under
load. Without wheel encoders, stable position holding and long-term drift
correction are not provided.

## Diagnostics and stop behavior

USB telemetry looks like `S=R A=125 G=-12 L=0 R=0`:

- State S is R (READY), A (ARMED), or F (FAULT).
- A is pitch relative to calibrated upright, in hundredths of a degree: 125 = 1.25°.
- G is corrected gyro rate in tenths of a degree/second: -12 = -1.2°/s.
- L/R are signed applied PWM values, including the motor polarity settings.

Telemetry runs at most five times per second and skips output when the USB
transmit buffer is full. The control loop uses measured elapsed time and a
time-based complementary filter; its 200 Hz rate is nominal, not a hard timing
guarantee, especially during SoftwareSerial reception.

A pitch beyond 30 degrees, a large plausible accelerometer tilt, an I2C/invalid
reading fault, a control gap over 20 ms, or a Bluetooth receive-buffer overflow
while armed disables the driver and latches FAULT. Return upright, send CAL,
wait for READY, and explicitly ARM again. No automatic restart occurs. These
software checks do not replace hardware current, voltage or battery protection.

## Verification

Built successfully for `arduino:avr:uno` with Arduino AVR Boards 1.8.8 and all
compiler warnings enabled: 17,934 bytes flash and 808 bytes static RAM, leaving
1,240 bytes for stack/local variables. No extra Arduino libraries are required.

The actual sketch also passed host-side behavior tests using simulated sensor
registers, pins, time, USB and Bluetooth. They cover arming interlocks, calibration,
direction/output limits, command framing, motion expiry, STOP/HOLD, fault recovery,
pitch/side falls, I2C errors/timeouts, invalid readings, a missed control deadline,
tuning restrictions, anti-windup, serial backpressure and timer rollover. Test
sources and reproduction instructions are in the repository's `tests` folder.
These checks do not simulate chassis dynamics or establish physical stability,
real AVR execution deadlines, motor current, or suitable PID gains.

## References

- [MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)
- [TB6612FNG carrier and power/control connections](https://www.pololu.com/product/713)
- [Arduino SoftwareSerial](https://docs.arduino.cc/learn/built-in-libraries/software-serial/)

The firmware was written for this project's pin mapping. The references document
the device interfaces; their example projects' PID gains are not used here.
