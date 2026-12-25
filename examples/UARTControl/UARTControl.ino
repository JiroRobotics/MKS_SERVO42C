#include <MKS_SERVO42C.h>

// UART-only control: no STEP, DIR or EN outputs are required by the library.
// Wire Teensy 4.1 Serial2 RX to MKS TX, TX to MKS RX, and connect ground.
// Adapt the UART and pins to the microcontroller being used.
const uint8_t RX_PIN = 7;
const uint8_t TX_PIN = 8;
const uint32_t DRIVER_BAUD = 115200; // Match the driver's menu settings.
const uint8_t DRIVER_ADDRESS = 0xE0;

const uint8_t SPEED_GEAR = 2;  // Native UART speed gear (not microsteps/s).
const uint32_t MOVE_STEPS = 3200; // Relative move, one turn at 200 * 16.

MKS_SERVO42C servo(Serial2);
using Result = MKS_SERVO42C::Result;
using Mode = MKS_SERVO42C::Mode;
using Direction = MKS_SERVO42C::Direction;
using MoveState = MKS_SERVO42C::UartMoveState;
bool moveStarted = false;

void setup() {
    Serial.begin(115200); // USB serial monitor.
    // The driver will execute the pulse trajectory internally in CR_UART mode.
    Result result = servo.begin(DRIVER_BAUD, DRIVER_ADDRESS, RX_PIN, TX_PIN);
    if (result == Result::Ok) result = servo.setMode(Mode::UART);
    if (result == Result::Ok) result = servo.uartEnable(true);
    if (result == Result::Ok) {
        // Command 0xFD acknowledges the start; completion arrives later.
        result = servo.uartMove(Direction::CW, SPEED_GEAR, MOVE_STEPS);
    }
    Serial.println(MKS_SERVO42C::resultName(result));
    moveStarted = (result == Result::Ok);
}

void loop() {
    servo.update(); // Process the asynchronous completion status of 0xFD.

    // Send 's' in the serial monitor to request a driver-side stop.
    // This is a communication command, not an independent emergency stop.
    // Keep it available even if the start ACK was lost.
    if (servo.mode() == Mode::UART && servo.connected() &&
        Serial.available() && Serial.read() == 's') {
        Serial.println(MKS_SERVO42C::resultName(servo.uartStop()));
    }

    if (!moveStarted) return;

    // An ACK is not physical completion. Watch the subsequent driver status.
    switch (servo.uartMoveState()) {
        case MoveState::Complete:
            Serial.println("Move complete.");
            break;
        case MoveState::Stopped:
            Serial.println("Move stopped.");
            break;
        case MoveState::Failed:
            Serial.println("Driver reported a failed move.");
            break;
        case MoveState::Unknown:
            Serial.println("Move status unknown. Check the driver.");
            break;
        default:
            return; // Still waiting for completion.
    }
    moveStarted = false;
    // Keep holding torque enabled until the application explicitly disables it.
}
