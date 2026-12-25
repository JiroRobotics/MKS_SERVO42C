#include <MKS_SERVO42C.h>

// Teensy 4.1 pin assignment. Adapt these pins and the hardware UART for
// other boards. The driver and microcontroller must share a common ground.
const uint8_t STEP_PIN = 34;  // Teensy output -> MKS STEP
const uint8_t DIR_PIN  = 35;  // Teensy output -> MKS DIR
const uint8_t EN_PIN   = 33;  // Teensy output -> MKS EN (active low)
const uint8_t RX_PIN   = 7;   // Teensy Serial2 RX <- MKS TX
const uint8_t TX_PIN   = 8;   // Teensy Serial2 TX -> MKS RX

// Match the address and baud rate currently selected on the MKS display.
const uint8_t DRIVER_ADDRESS = 0xE0;
const uint32_t DRIVER_BAUD = 115200;

MKS_SERVO42C servo(Serial2, STEP_PIN, DIR_PIN, EN_PIN);
using Result = MKS_SERVO42C::Result;
using Mode = MKS_SERVO42C::Mode;

void setup() {
    Serial.begin(115200); // USB serial monitor, separate from the driver UART.

    // Initialize the local UART, then explicitly select the driver's vFOC mode.
    // If already configured, begin(..., Mode::VFOC) avoids rewriting flash.
    Result result = servo.begin(DRIVER_BAUD, DRIVER_ADDRESS, RX_PIN, TX_PIN);
    if (result == Result::Ok) result = servo.setMode(Mode::VFOC);
    if (result != Result::Ok) {
        Serial.println(MKS_SERVO42C::resultName(result));
        return;
    }

    // Optional persistent settings (check the return status before continuing):
    // servo.setDriverAddress(0xE1);   // The local address follows a successful ACK.
    // servo.setDriverBaudRate(38400); // The local baud rate follows a successful ACK.
    // servo.setMicrosteps(16);       // Update the local angle scale afterward.

    // Direct 0x30 read: the result contains the driver's native multi-turn angle.
    // No encoder structure or STEP/DIR angle scale is required for this read.
    double angle = servo.readEncoderAngleDeg();
    if (servo.lastReadResult() == Result::Ok) {
        Serial.print("Direct encoder angle [deg]: ");
        Serial.println(angle, 4);
    } else {
        Serial.println(MKS_SERVO42C::resultName(servo.lastReadResult()));
    }

    // The local STEP/DIR interface remains disabled. No motion is commanded.
}

void loop() {
    // wait at current position
    servo.update();
}
