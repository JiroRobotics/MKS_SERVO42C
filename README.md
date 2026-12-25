# MKS SERVO42C Arduino library

An independent Arduino library for the Makerbase MKS SERVO42C closed-loop stepper
driver **V1.1**, implementing the serial protocol in the
[V1.1.2 user manual](https://github.com/makerbase-mks/MKS-SERVO42C/blob/MKS-SERVO42C-V1.1/User%20Manual/MKS%20SERVO42C%20User%20Manual%20V1.1.2.pdf).

The library combines AccelStepper STEP/DIR motion with a cooperative, periodic
UART angle reconstruction worker. Angle estimates with an accuracy of about 0.3 degrees are possible at a frequency of 500 Hz. 
The library also exposes typed wrappers for the driver's UART settings, diagnostics and motion commands.

**Status:** 0.2.0, experimental. All four v0.1.1 examples work on a Teensy 4.1 with the V1.1 driver.

## Installation

1. Install [AccelStepper](https://www.airspayce.com/mikem/arduino/AccelStepper/)
   using Arduino IDE's Library Manager.
2. Install this library through **Sketch > Include Library > Add .ZIP Library**,
   or copy the `MKS_SERVO42C` directory into your Arduino sketchbook's
   `libraries` folder.
3. Open an example under **File > Examples > MKS SERVO42C**.
4. Adapt pin numbers, the **currently configured** driver address, baud rate,
   motor size, and microstep division.

The library does not create a thread, timer interrupt, RTOS task, or dynamic
allocation of its own. It needs one hardware UART, the Arduino core and
AccelStepper. It is designed for one driver on an exclusively owned UART; it
does not yet implement multidrop bus arbitration, half-duplex RS-485 or shared
serial ports.

### Platform support

| Platform | UART initialization |
|---|---|
| Teensy 4.x | Pass a hardware serial port such as `Serial2`. `setRX()` and `setTX()` select valid alternate pins. |
| Teensy 3.x | Uses the core's hardware UART pin selection API. Not hardware-tested. |
| ESP32 | Pass a `HardwareSerial` and optional RX/TX GPIOs to `begin()`. |
| Other Arduino cores | Use the UART's default pins; pass no RX/TX overrides. For core-specific UART setup, initialize it outside the library and call `beginAttached()`. |

This is not a real-core compilation matrix. Some boards do not expose
`HardwareSerial` or `availableForWrite()` in the required form, and not all
microcontrollers can sustain 500 Hz feedback and high pulse rates.

## Hardware setup

Example for the previously tested Teensy 4.1:

| Signal | Teensy pin |
|---|---:|
| STEP | 34 |
| DIR | 35 |
| EN | 33 |
| UART RX (connected to driver TX) | 7 |
| UART TX (connected to driver RX) | 8 |
| GND | Common ground |

Use the correct logic voltage for the driver and microcontroller. The Teensy
4.1 UART is 3.3 V; do not connect 5 V or RS-232 signals directly. Ensure the
driver is powered and calibrated, and use the EN polarity selected on its
display. The examples assume the driver's EN input is active low. If it is
active high, call `setLocalEnablePolarity(false)` **before** `begin()`.
If the driver is in Hold/Always mode, disconnecting STEP pulses does not remove
motor torque. Verify electrical enable and holding behavior independently.

The examples generate real motor motion. Secure the test setup, use a small
motion range first, and provide an independent means of stopping the motor.
Do not perform encoder calibration with a load attached.

## Quick start: vFOC with rotor feedback

```cpp
#include <MKS_SERVO42C.h>

// Teensy 4.1: STEP = 34, DIR = 35, EN = 33 (active low).
MKS_SERVO42C servo(Serial2, 34, 35, 33);
using Mode = MKS_SERVO42C::Mode;
using Result = MKS_SERVO42C::Result;

bool ready = false;
bool commanded = false;

void setup() {
    Serial.begin(115200);

    // Serial2 RX = 7 (driver TX), TX = 8 (driver RX).
    // These are the settings already active on the physical driver.
    Result r = servo.begin(115200, 0xE0, 7, 8);
    if (r == Result::Ok) r = servo.setMode(Mode::VFOC);
    if (r != Result::Ok) {
        Serial.println(MKS_SERVO42C::resultName(r));
        return;
    }

    servo.setMaxSpeed(6000);      // microsteps/s
    servo.setAcceleration(16000); // microsteps/s^2
    servo.setCurrentPosition(0);  // local coordinate only

    // The device is configured for a 200 full-step motor, 16 microsteps.
    servo.setStepsPerRevolution(200 * 16);
    servo.setErrorSign(-1);       // Determine this sign for your direction convention.

    ready = servo.enableStepDir() && servo.startFeedback(500.0f);
    if (!ready) servo.disableStepDir();
}

void loop() {
    servo.update();               // Call as frequently as possible.

    if (ready && !commanded && servo.feedbackFresh()) {
        commanded = servo.moveTo(3200); // One revolution, absolute microsteps.
    }

    // Direct cached getters: no extra UART requests, no waiting for a reply.
    // These can be used in a separate, rate-limited output or control task.
    // double angle = servo.rotorAngleDeg();
    // double error = servo.angleErrorDeg();
}
```

The example intentionally has no `delay()` in `loop()`. AccelStepper can
produce at most one step per `run()` call. Therefore the application must
service `update()` faster than the shortest desired step interval, including
the execution time of other application code. The built-in STEP pulse width
defaults to 5 microseconds and is configurable; verify it for your hardware.

### Setting the driver mode, address, baud and pins

Distinguish between **local UART setup** and **persistent driver settings**.

- `begin(baud, address, rxPin, txPin, assumedMode)` initializes the local
  UART using the settings already on the driver. It does not send anything,
  does not validate connectivity, and does not enable STEP/DIR motion.
- `beginAttached(baud, address, assumedMode)` attaches to a UART that the
  sketch has already initialized, using the specified current baud rate.
- `setMode(Mode::VFOC)`, `setMode(Mode::UART)` or
  `setMode(Mode::OpenLoop)` sends command 0x82. If the driver is already
  configured correctly, pass its mode as the fifth argument of `begin()`
  instead of rewriting persistent settings on every boot.
- `setDriverAddress(0xE1)` sends 0x8B using the **old** address. On a
  successful ACK, the library uses the new address. Valid addresses:
  0xE0 through 0xE9.
- `setDriverBaudRate(115200)` sends 0x8A at the **old** baud. On ACK,
  the library changes the local UART baud if it initialized that port.
  Supported baud rates: 9600, 19200, 25000, 38400, 57600, 115200.
  With `beginAttached()`, a successful driver-side change returns
  `ReconnectRequired`; reinitialize your UART and attach at the new baud.
- On an unacknowledged baud or address change, the library disconnects
  logically instead of guessing the new setting. Inspect the display and
  reconnect using the active settings. Some firmware revisions may require
  a power cycle for changed settings to take effect.
- `restoreDefaults()` invalidates the connection and angle scale.
  The manual requires a power cycle; check the resulting baud/address/mode.
- Teensy UART pin selection is restricted to that hardware port's valid pins.
  The core may silently ignore an unsupported pin selection; verify wiring
  and the first ACK. On ESP32 use supported GPIOs. On other cores,
  specifying alternate pins returns `UnsupportedPins`.

Change settings while stationary with STEP/DIR and UART motion disabled.
Changes can persist in driver flash; avoid writing them repeatedly at loop
frequency. Changing motor type requires re-calibration and makes the local
degree scale invalid. For settings that may change the physical coordinate
system (mode, direction, microstep division, calibration, homing, re-enabling),
re-establish your position reference before trusting feedback.

## STEP/DIR motion API

All movement settings are in pulses/microsteps, independent of the configured
microstep division. The device performs its own closed-loop control in vFOC;
AccelStepper generates the target pulse trajectory.

| Method | Meaning |
|---|---|
| `setMaxSpeed(float)` | Maximum microsteps/s |
| `setAcceleration(float)` | Acceleration, microsteps/s² |
| `setMinPulseWidth(uint16_t)` | STEP pulse width, microseconds |
| `moveTo(long)` | Absolute microstep target |
| `move(long)` | Relative to the currently emitted pulse position |
| `stop()` | AccelStepper decelerated stop; keeps holding enabled |
| `setCurrentPosition(long)` | Change **local** counter, when stopped and feedback stopped |
| `currentPosition()` | Pulses emitted in the local coordinate convention |
| `targetPosition()` / `distanceToGo()` / `speed()` | AccelStepper state, in microsteps or microsteps/s |
| `isMoving()` | Local trajectory active, not a physical shaft motion detector |
| `enableStepDir()` | Enable local stepping and drive EN active, if connected |
| `disableStepDir()` | Cancel local target, stop feedback, drive EN inactive if connected |
| `setLocalEnablePolarity(bool)` | Configure local EN logic, does not send driver settings |
| `setStepsPerRevolution(uint32_t)` | Set the local angular conversion factor |
| `setpointAngleDeg()` | Current pulse counter converted to degrees, or NaN without a scale |

Motion functions return `bool` where a request can be refused, e.g. before
the interface is enabled or in UART mode. Local pulse positions are signed
32-bit counts on intended Arduino targets. Keep the range and speed
within AccelStepper and the driver limits. `enableStepDir()` and
`disableStepDir()` are not safety-certified motor power controls.

If no EN pin is supplied, enabling/disabling only gates creation of STEP
pulses in software. Configure the physical EN input separately.

## Feedback worker

The direct 0x30 encoder reading can be a relatively slow-updating value (around ~100ms),
even when the serial response arrives quickly. The 0x39 response however contains a
frequently updated, signed 16-bit position error, in units of 360° / 65536. The reconstructed
position is:

```text
setpoint_deg = emitted_steps_at_rx * 360 / steps_per_revolution
error_deg    = error_sign * raw_error * 360 / 65536
rotor_deg    = setpoint_deg - error_deg
```

The worker captures the AccelStepper position when the first reply byte is
read, not at the last command target or at the next loop iteration. This
reduces the mismatch caused by asynchronous sampling. The remaining transport
delay, driver internal sampling age and direction/zero-offset errors are not
observable from the UART packet. This is a relative reconstructed position,
not a new absolute encoder measurement or a guarantee of servo-loop timing.
A high precision quadrature encoder was used to validate the calculated encoder value, 
with the average error at around 0.3 degrees (mainly due to UART delay).
The feedback is monitoring only; it does not feed back into AccelStepper.

- `setStepsPerRevolution(3200)`: set the actual number of **input pulses per
  shaft revolution**. This is typically full steps per revolution multiplied
  by microstepping, e.g. 200 × 16, but verify the actual device configuration.
- `setErrorSign(+1)` uses the native protocol convention (default).
  `setErrorSign(-1)` matches the specific tested Teensy setup. Verify the
  sign under motion; a reversed or incorrectly scaled signal can give
  misleading results.
- `startFeedback(500)`: request a 500 Hz polling schedule (2 ms).
  Requires a configured scale, CR_vFOC mode, and local STEP/DIR enable.
- `stopFeedback()`: stop future requests and invalidate the cache; an
  outstanding reply is still drained before another command is sent.
- `setFeedbackTimeoutUs(us)`: optional response timeout override.
  The default is 1500 us at 115200 baud and is increased for slower baud rates.
- `feedback()`: most recent data, including validity, timestamps (microseconds
  since MCU boot, wrapping as `micros()` does), sequence number, sampled
  pulse position, setpoint angle, signed raw/error angle and rotor angle.
- `feedbackFresh(maxAgeUs)`: checks validity and age (default 10 ms).
  The three scalar angle getters return NaN if stale/invalid:
  - `rotorAngleDeg(maxAgeUs)`: reconstructed rotor angle in degrees.
  - `sampledSetpointAngleDeg(maxAgeUs)`: pulse-derived setpoint at the
    feedback timestamp. Unlike `setpointAngleDeg()`, this is not the
    current pulse counter at the instant of the getter call.
  - `angleErrorDeg(maxAgeUs)`: error angle using the configured error sign.
- `feedbackTimestampUs()`, `feedbackSequence()`, `feedbackRoundTripUs()`:
  timing and sequence of the latest successful sample. Check freshness
  first; the metadata is not cleared on every failed poll.
- `feedbackResult()` and `feedbackStats()`: last worker result and cumulative
  request, valid, timeout, checksum error and missed-deadline counts.

Most applications do not need to access any feedback structure. Call the
getters consecutively after `update()` to retrieve measurements associated
with the same successful 0x39 response:

```cpp
servo.update();
if (servo.feedbackFresh()) {
    double setpoint = servo.sampledSetpointAngleDeg();
    double rotor = servo.rotorAngleDeg();
    double error = servo.angleErrorDeg();
    uint32_t sampleUs = servo.feedbackTimestampUs();
    // Use these values without another UART request.
}
```

See VFOCPositionControl for a complete sketch printing these angles to
the Serial Monitor or Serial Plotter at a separate, configurable rate.

The requested frequency is a schedule, not a hard real-time guarantee. Each
0x39 cycle uses 7 bytes on the wire, or about 608 us of 8N1 wire time at
115200 baud, plus driver processing and loop latency. Invalid or late
responses are never intentionally substituted with a zero error. After an
error, a 10 ms receive-silence guard reduces the chance of associating a late
frame with a new command. Since the protocol has no command ID in its replies,
arbitrarily late or duplicate frames cannot be detected perfectly.

**No background thread is created.** Do not call the library concurrently,
from interrupts or from multiple RTOS tasks. The worker does not synchronously
wait for replies or TX space; the short configured STEP pulse, core UART
implementation and your own application code still consume execution time.

## UART wrappers

All wrappers below are synchronous command transactions. Configuration and
motion commands return a scoped `Result` enum; data reads can return the
measurement directly. They use the same receive state machine as the worker,
temporarily suspend new feedback requests and continue `update()` during the
wait. The default manual response timeout is 100 ms; timeouts during
calibration or zero return can be longer. Use `setCommandTimeoutUs()` to
change the default. Do not call blocking wrappers in the time-critical
feedback loop. Cached feedback getters do not issue commands.

For direct reads, floating-point methods return NaN on failure. Integer and
boolean methods return zero or false on failure; these are also valid data,
so check `lastReadResult()` immediately after the read. The status tracks the
last manual data read, not the most recent configuration command or feedback
poll. The original overloads accepting output references are still available
and assign their output only on success.

```cpp
double angle = servo.readEncoderAngleDeg(); // Synchronous 0x30 request.
if (servo.lastReadResult() == MKS_SERVO42C::Result::Ok) {
    Serial.println(angle, 4);
}
```

An ACK confirms a protocol response, not physical completion or safety.
The driver does not echo the command ID in its reply, so only one transaction
is outstanding. Do not independently write to the same hardware UART.

### Diagnostics (manual §5.1)

| Command | Direct method | Return value |
|---|---|---|
| 0x30 | `readEncoderAngleDeg()` | Native multi-turn angle in degrees (double) |
| 0x30 | `readEncoderCounts()` | Combined signed turns and phase (int64_t) |
| 0x33 | `readPulseCount()` | Driver's signed received pulse count (int32_t) |
| 0x39 | `readAngleErrorRaw()` | Native signed angle error (int16_t) |
| 0x39 | `readAngleErrorDeg()` | Native angle error in degrees, without configured sign correction (double) |
| 0x3A | `readEnableStatus()` | Device-reported enable status (bool) |
| 0x3D | `releaseStall()` | Release locked-rotor protection (Result) |
| 0x3E | `readStallStatus()` | Whether protection is active (bool) |
| 0x36 | `readLegacyShaftAngleRaw()` | Older V1.1 wiki command, firmware-dependent (int32_t) |

For detailed decoding, `readEncoder(EncoderPosition&)` returns the signed
turn count and unsigned phase with the `counts()` and `toDegrees()` helpers.
All earlier read methods that accept output references remain supported.

### Settings (manual §5.2)

| Command | Method | Argument / notes |
|---|---|---|
| 0x80 | `calibrateEncoder(timeoutUs)` | Unload motor; can move it; default 60 s |
| 0x81 | `setMotorType(MotorType)` | `Deg0_9` or `Deg1_8`; recalibrate afterward |
| 0x82 | `setMode(Mode)` | OpenLoop / VFOC / UART |
| 0x83 | `setOpenLoopCurrent(mA)` | 0–3000 in 200 mA increments per PDF; verify hardware current rating |
| 0x84 | `setMicrosteps(uint16_t)` | 1–255, one-byte field; see note below |
| 0x85 | `setEnableMode(EnableMode)` | ActiveLow / ActiveHigh / Always |
| 0x86 | `setDirection(Direction)` | CW / CCW |
| 0x87 | `setScreenAutoOff(bool)` | Screen timeout |
| 0x88 | `setStallProtection(bool)` | Locked-rotor protection |
| 0x89 | `setInterpolation(bool)` | Microstep interpolation |
| 0x8A | `setDriverBaudRate(uint32_t)` | One of the six documented baud rates |
| 0x8B | `setDriverAddress(uint8_t)` | 0xE0–0xE9 |
| 0x3F | `restoreDefaults()` | Requires power cycle and reconnect |

The manual mentions 256 subdivisions in the menu but does not define the
one-byte encoding for 256 in the UART command. The wrapper deliberately
rejects 256 instead of guessing. Select it on the device menu if supported,
then supply the corresponding pulse/revolution scale locally.

### Zero mode (manual §5.3)

| Command | Method |
|---|---|
| 0x90 | `setZeroMode(ZeroMode::Disabled/Direction/Nearest)` |
| 0x91 | `storeZeroPosition()` |
| 0x92 | `setZeroSpeed(uint8_t gear)`, 0–4 |
| 0x93 | `setZeroDirection(Direction)` |
| 0x94 | `goToZero(timeoutUs)` |

The zero-mode commands can change the motor's physical reference and invoke
driver-controlled movement. `goToZero()` waits for the documented reply,
not for independently verified mechanical completion. Confirm the shaft has
stopped, then re-reference the local pulse counter before resuming vFOC
feedback.

### Internal control parameters (manual §5.4)

| Command | Method |
|---|---|
| 0xA1 | `setPositionKp(uint16_t)` |
| 0xA2 | `setPositionKi(uint16_t)` |
| 0xA3 | `setPositionKd(uint16_t)` |
| 0xA4 | `setDriverAcceleration(uint16_t)` |
| 0xA5 | `setMaxTorque(uint16_t)`, 0–1200 |

The PID, acceleration and torque parameters are native driver values;
they are not SI units and are unrelated to `setAcceleration()` in
AccelStepper. The manual explicitly warns that excessive internal
acceleration can damage the driver. Use only appropriate verified values.

### UART control (manual §5.5)

Only available in `Mode::UART`. Enable using `uartEnable(true)` before motion.

| Command | Method | Behavior |
|---|---|---|
| 0xF3 | `uartEnable(bool)` | Driver-side UART enable/disable |
| 0xF6 | `uartRun(Direction, uint8_t gear)` | Continuous motion |
| 0xF7 | `uartStop()` | Driver-side stop request |
| 0xFF C8 | `uartSaveSpeedOnPowerUp()` | Store the last continuous-speed configuration; may start motion on power-up |
| 0xFF CA | `uartClearSpeedOnPowerUp()` | Clear saved speed |
| 0xFD | `uartMove(Direction, uint8_t gear, uint32_t pulses)` | Relative pulse count; waits for start ACK only |

Speed gear is a native seven-bit value (1–127), not RPM or microsteps/s.
Consult the manual's formula and the motor's limits before selecting a gear.
The top bit of the command encodes the direction.

After 0xFD, call `update()` until `uartMoveState()` reports Complete,
Failed, Stopped or Unknown. A start ACK is not a completed move. Ordinary
UART commands are rejected with Busy while a finite move is pending
because its asynchronous completion could be mistaken for another reply.
Stop and disable are exceptions: the parser recognizes a completion status
arriving before their ACK. After a lost ACK, physical state can still be
ambiguous; a software stop is not a substitute for an independent safe
stop mechanism. There is intentionally no arbitrary completion deadline,
since motion length and speed are caller-defined.

```cpp
MKS_SERVO42C servo(Serial2);
servo.begin(115200, 0xE0, 7, 8);
servo.setMode(MKS_SERVO42C::Mode::UART);
servo.uartEnable(true);
servo.uartMove(MKS_SERVO42C::Direction::CW, 2, 3200);
// In loop(): servo.update(); inspect servo.uartMoveState().
```

In real application code, check **every** return value before sending the
next command, as illustrated in the included UARTControl example.

## Examples

- **BasicSetup:** configure local UART and mode, read the encoder angle directly.
- **VFOCPositionControl:** alternate positions with AccelStepper, reconstruct
  rotor angle at 500 Hz, display sampled setpoint, rotor, and error at 20 Hz
  in the Serial Monitor or Serial Plotter. Adjust `PRINT_INTERVAL_MS` to
  change the output period independently of the feedback frequency.
- **RotorAngleFeedback:** one revolution with 500 Hz feedback and 20 Hz CSV
  output using scalar feedback getters.
- **UARTControl:** start a relative UART move, inspect asynchronous completion,
  and send stop on terminal input.

## References

- [SERVO42C V1.1.2 manual, Makerbase repository](https://github.com/makerbase-mks/MKS-SERVO42C/blob/MKS-SERVO42C-V1.1/User%20Manual/MKS%20SERVO42C%20User%20Manual%20V1.1.2.pdf)
- [Makerbase V1.1 serial communication wiki](https://github.com/makerbase-mks/MKS-SERVO42C/wiki/Serial-communication-description) — some older command layouts differ from the PDF.
- [AccelStepper documentation](https://www.airspayce.com/mikem/arduino/AccelStepper/)
- [Teensy hardware serial documentation](https://www.pjrc.com/teensy/td_uart.html)
- [Arduino-ESP32 hardware serial documentation](https://docs.espressif.com/projects/arduino-esp32/en/latest/libraries/serial.html)

This is not affiliated with or endorsed by Makerbase. The library is original
implementation code under the MIT license; AccelStepper remains a separate
dependency under its own license.

This library was largely auto-generated using ChatGPT 6.2 and tested on a Teensy 4.1.
