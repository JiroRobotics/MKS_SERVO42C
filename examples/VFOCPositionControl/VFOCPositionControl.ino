#include <MKS_SERVO42C.h>

// Wiring for Teensy 4.1; use compatible logic levels and a common ground.
const uint8_t STEP_PIN = 34; // Output -> MKS STEP (one pulse per microstep).
const uint8_t DIR_PIN  = 35; // Output -> MKS DIR (direction).
const uint8_t EN_PIN   = 33; // Output -> MKS EN (active low).
const uint8_t RX_PIN   = 7;  // Serial2 RX <- MKS TX.
const uint8_t TX_PIN   = 8;  // Serial2 TX -> MKS RX.

// These settings must match the driver's display/menu.
const uint32_t DRIVER_BAUD = 115200;
const uint8_t DRIVER_ADDRESS = 0xE0;
const long STEPS_PER_REV = 200L * 16;  // 1.8-degree motor, 16 microsteps.

// Movement and measurement settings.
const float MAX_SPEED = 6000;         // Microsteps/s.
const float ACCELERATION = 16000;     // Microsteps/s^2.
const float FEEDBACK_HZ = 500;        // 0x39 request every 2 ms.
const uint32_t PRINT_INTERVAL_MS = 50; // Print at 20 Hz, not at the feedback rate.

MKS_SERVO42C servo(Serial2, STEP_PIN, DIR_PIN, EN_PIN);
using Result = MKS_SERVO42C::Result;
using Mode = MKS_SERVO42C::Mode;

bool ready = false;
long target = 0;
uint32_t lastPrintMs = 0;

void setup() {
    Serial.begin(115200); // USB serial monitor or Serial Plotter.

    // Open the configured UART and select STEP/DIR closed-loop operation.
    Result result = servo.begin(DRIVER_BAUD, DRIVER_ADDRESS, RX_PIN, TX_PIN);
    if (result == Result::Ok) result = servo.setMode(Mode::VFOC);
    if (result != Result::Ok) {
        Serial.println(MKS_SERVO42C::resultName(result));
        return;
    }

    // The local AccelStepper coordinate is measured in emitted microsteps.
    // Zero is a local reference; it does not change the driver's stored zero.
    servo.setMaxSpeed(MAX_SPEED);
    servo.setAcceleration(ACCELERATION);
    servo.setCurrentPosition(0);

    // Required to convert the emitted microsteps to degrees.
    servo.setStepsPerRevolution(STEPS_PER_REV);
    servo.setErrorSign(-1); // Matches the tested motor direction; verify yours.

    // Enable STEP/DIR and start nonblocking angle-error feedback.
    ready = servo.enableStepDir() && servo.startFeedback(FEEDBACK_HZ);
    if (!ready) {
        servo.disableStepDir();
        Serial.println("Feedback setup failed.");
    }
}

void loop() {
    servo.update(); // Call as often as possible. Do not use delay() here.
    if (!ready) return;

    // Alternate between zero and one revolution. Start a new move only when
    // the local trajectory has finished and the feedback value is fresh.
    if (!servo.isMoving() && servo.feedbackFresh()) {
        target = (target == 0) ? STEPS_PER_REV : 0;
        servo.moveTo(target);
    }

    // Read the cached values, all from the same 0x39 measurement.
    // The labels can be displayed directly in the Arduino Serial Plotter.
    // Skip output if the serial buffer is too full to hold a short line.
    if (millis() - lastPrintMs >= PRINT_INTERVAL_MS &&
        Serial.availableForWrite() >= 56) {
        lastPrintMs = millis();

        double setpoint = servo.sampledSetpointAngleDeg();
        double rotor = servo.rotorAngleDeg();
        double error = servo.angleErrorDeg();

        // Invalid/stale feedback is printed as NaN rather than as a fake zero.
        Serial.print("Setpoint:");
        Serial.print(setpoint, 3);
        Serial.print("\tRotor:");
        Serial.print(rotor, 3);
        Serial.print("\tError:");
        Serial.println(error, 3);
    }
}
