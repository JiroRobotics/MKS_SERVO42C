#include <MKS_SERVO42C.h>

// Teensy 4.1 wiring (driver and MCU must share GND).
const uint8_t STEP_PIN = 34; // Output -> MKS STEP.
const uint8_t DIR_PIN  = 35; // Output -> MKS DIR.
const uint8_t EN_PIN   = 33; // Output -> MKS EN, active low.
const uint8_t RX_PIN   = 7;  // Serial2 RX <- MKS TX.
const uint8_t TX_PIN   = 8;  // Serial2 TX -> MKS RX.

const uint8_t DRIVER_ADDRESS = 0xE0;
const uint32_t DRIVER_BAUD = 115200; // Slower baud rates might require lowering FEEDBACK_HZ
const long STEPS_PER_REV = 200L * 16; // Match motor type and MStep setting.
const float FEEDBACK_HZ = 500; // 2 ms per query; only possible at 115200 baud
const uint32_t PRINT_INTERVAL_MS = 50; // 20 Hz CSV output.

MKS_SERVO42C servo(Serial2, STEP_PIN, DIR_PIN, EN_PIN);
using Result = MKS_SERVO42C::Result;
using Mode = MKS_SERVO42C::Mode;

bool ready = false;
bool moveStarted = false;
uint32_t lastPrintMs = 0;
uint32_t lastSequence = 0;

void setup() {
    Serial.begin(115200); // USB monitor; driver is connected to Serial2.

    Result result = servo.begin(DRIVER_BAUD, DRIVER_ADDRESS, RX_PIN, TX_PIN);
    if (result == Result::Ok) result = servo.setMode(Mode::VFOC);
    if (result != Result::Ok) {
        Serial.println(MKS_SERVO42C::resultName(result));
        return;
    }

    // Configure the local angle conversion and AccelStepper trajectory.
    servo.setStepsPerRevolution(STEPS_PER_REV);
    servo.setErrorSign(-1); // Verify sign for your motor's direction.
    servo.setMaxSpeed(6000);      // Microsteps/s.
    servo.setAcceleration(16000); // Microsteps/s^2.
    servo.setCurrentPosition(0);  // Local reference, not the hardware encoder zero.

    ready = servo.enableStepDir() && servo.startFeedback(FEEDBACK_HZ);
    if (!ready) {
        servo.disableStepDir();
        Serial.println("Feedback setup failed.");
    }
}

void loop() {
    // Runs the local step generator and processes nonblocking UART feedback.
    servo.update();
    if (!ready) return;

    // Make a single one-revolution move after the first valid measurement.
    if (!moveStarted && servo.feedbackFresh()) {
        moveStarted = servo.moveTo(STEPS_PER_REV);
    }

    // Log a new valid sample at most 20 times per second. The reconstructed
    // angle and sampled setpoint share the first-response-byte timestamp.
    if (servo.feedbackFresh() && servo.feedbackSequence() != lastSequence &&
        millis() - lastPrintMs >= PRINT_INTERVAL_MS &&
        Serial.availableForWrite() >= 48) {
        lastPrintMs = millis();
        lastSequence = servo.feedbackSequence();

        const uint32_t timeUs = servo.feedbackTimestampUs();
        const double setpoint = servo.sampledSetpointAngleDeg();
        const double error = servo.angleErrorDeg();
        const double rotor = servo.rotorAngleDeg();

        // CSV: time_us,setpoint_deg,error_deg,rotor_deg (time since boot).
        Serial.print(timeUs);
        Serial.print(',');
        Serial.print(setpoint, 4);
        Serial.print(',');
        Serial.print(error, 4);
        Serial.print(',');
        Serial.println(rotor, 4);
    }
}
