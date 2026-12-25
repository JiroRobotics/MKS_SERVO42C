#ifndef MKS_SERVO42C_H
#define MKS_SERVO42C_H

#include <Arduino.h>
#include <AccelStepper.h>
#include <stdint.h>

// Teensy 4.x exposes alternate-pin selection on the derived UART class.
#if defined(TEENSYDUINO) && defined(__IMXRT1062__)
using Servo42CSerial = HardwareSerialIMXRT;
#else
using Servo42CSerial = HardwareSerial;
#endif

/**
 * Makerbase MKS SERVO42C V1.1 driver, using the V1.1.2 manual protocol.
 * One exclusively owned hardware UART and, optionally, STEP/DIR/EN pins.
 * Call update() frequently from one thread; do not call it from an ISR.
 */
class MKS_SERVO42C {
public:
    enum class Mode : uint8_t { OpenLoop = 0, VFOC = 1, UART = 2, Unknown = 255 };
    enum class Result : uint8_t {
        Ok, NotStarted, InvalidArgument, UnsupportedPins, WrongMode, Busy,
        Timeout, ChecksumError, Rejected, UnexpectedResponse, WriteError,
        ReconnectRequired
    };
    enum class MotorType : uint8_t { Deg0_9 = 0, Deg1_8 = 1 };
    enum class EnableMode : uint8_t { ActiveLow = 0, ActiveHigh = 1, Always = 2 };
    enum class Direction : uint8_t { CW = 0, CCW = 1 };
    enum class ZeroMode : uint8_t { Disabled = 0, Direction = 1, Nearest = 2 };
    enum class UartMoveState : uint8_t { Idle, Running, Complete, Stopped, Failed, Unknown };
    struct EncoderPosition {
        int32_t turns;
        uint16_t phase;
        int64_t counts() const { return int64_t(turns) * 65536 + phase; }
        double toDegrees() const { return double(counts()) * 360.0 / 65536.0; }
    };
    struct Feedback {
        bool valid = false;           // False after a failed poll or invalidation.
        uint32_t sequence = 0;        // Increments on each valid measurement.
        uint32_t requestUs = 0;
        uint32_t sampleUs = 0;        // Local reception time of the first reply byte.
        uint32_t receivedUs = 0;
        long setpointSteps = 0;
        int16_t rawError = 0;
        double setpointDeg = 0;
        double errorDeg = 0;
        double rotorDeg = 0;
        uint32_t roundTripUs() const { return receivedUs - requestUs; }
    };
    struct FeedbackStats {
        uint32_t requests = 0, valid = 0, timeouts = 0, checksumErrors = 0, missed = 0;
    };

    static constexpr int16_t NoPin = -1;

    explicit MKS_SERVO42C(Servo42CSerial& serial, int16_t stepPin = NoPin,
                         int16_t dirPin = NoPin, int16_t enablePin = NoPin);

    // Host-side connection only: use the driver's CURRENT address and baud.
    // The assumed mode is optional; setMode() actually writes the driver.
    Result begin(uint32_t baud = 38400, uint8_t address = 0xE0,
                 int16_t rxPin = NoPin, int16_t txPin = NoPin,
                 Mode assumedMode = Mode::Unknown);
    // For cores that need custom UART setup, initialize the UART externally first.
    Result beginAttached(uint32_t baud, uint8_t address = 0xE0,
                         Mode assumedMode = Mode::Unknown);
    bool connected() const { return _started; } // Host configured, NOT a liveness probe.
    uint8_t address() const { return _address; }
    uint32_t baudRate() const { return _baud; }
    Mode mode() const { return _mode; }
    static const char* resultName(Result result);

    // Cooperative worker. Runs AccelStepper and services the UART without waiting
    // for a reply or for space in the UART transmit buffer.
    void update();

    // STEP/DIR motion: units are pulses (microsteps), pulses/s and pulses/s^2.
    bool setMaxSpeed(float stepsPerSecond);
    bool setAcceleration(float stepsPerSecondSquared);
    bool setMinPulseWidth(uint16_t microseconds);
    bool moveTo(long absoluteSteps);
    bool move(long relativeSteps);
    bool stop();                     // Decelerated AccelStepper stop.
    bool setCurrentPosition(long steps);
    long currentPosition();
    long targetPosition();
    long distanceToGo();
    float speed();
    bool isMoving();
    // Explicitly enable local STEP/DIR generation; never enables on begin().
    bool enableStepDir();
    void disableStepDir();           // Cancels the local target; EN driven inactive if wired.
    bool stepDirEnabled() const { return _stepEnabled; }
    bool setLocalEnablePolarity(bool activeLow);
    // Conversion only, does not modify the driver. Required for angle feedback.
    bool setStepsPerRevolution(uint32_t pulsesPerRevolution);
    uint32_t stepsPerRevolution() const { return _stepsPerRev; }
    double setpointAngleDeg();       // NaN if scale is not configured.

    // Periodic 0x39 feedback, only in CR_vFOC. Default sign is the native
    // protocol sign; setErrorSign(-1) if the chosen STEP direction requires it.
    bool setErrorSign(int8_t sign);
    bool startFeedback(float frequencyHz = 500.0f); // STEP/DIR must be enabled.
    void stopFeedback();
    bool feedbackRunning() const { return _feedbackRunning; }
    bool setFeedbackTimeoutUs(uint32_t timeoutUs);
    // Simple cached feedback getters: no additional UART traffic.
    // Angle getters return NaN if the latest sample is invalid or too old.
    bool feedbackFresh(uint32_t maxAgeUs = 10000) const;
    double rotorAngleDeg(uint32_t maxAgeUs = 10000) const;
    double sampledSetpointAngleDeg(uint32_t maxAgeUs = 10000) const;
    double angleErrorDeg(uint32_t maxAgeUs = 10000) const;
    // Timestamp, sequence and latency describe the last successful sample;
    // check feedbackFresh() before using them as current data.
    uint32_t feedbackTimestampUs() const { return _feedback.sampleUs; }
    uint32_t feedbackSequence() const { return _feedback.sequence; }
    uint32_t feedbackRoundTripUs() const { return _feedback.roundTripUs(); }

    // Optional detailed diagnostics for advanced applications.
    const Feedback& feedback() const { return _feedback; }
    const FeedbackStats& feedbackStats() const { return _stats; }
    Result feedbackResult() const { return _feedbackResult; }

    // Synchronous UART wrappers, V1.1.2 manual sections 5.1-5.5.
    // They wait for an ACK/data/timeout while update() continues stepping.
    // Automatic feedback is suspended during these calls. Avoid calling them
    // in the fast control loop; use the cached feedback getters there instead.
    bool setCommandTimeoutUs(uint32_t timeoutUs);

    // Direct-value read API. Floating-point reads return NaN on failure;
    // integer/bool reads return 0/false on failure. Check lastReadResult()
    // to distinguish a valid zero/false from a failed transaction.
    double readEncoderAngleDeg();   // Direct 0x30 angle, native multi-turn convention.
    int64_t readEncoderCounts();    // Combined signed turns and phase.
    int32_t readPulseCount();
    int16_t readAngleErrorRaw();
    double readAngleErrorDeg();      // Direct 0x39, native sign (not errorSign).
    bool readEnableStatus();
    bool readStallStatus();
    int32_t readLegacyShaftAngleRaw();
    Result lastReadResult() const { return _lastReadResult; }

    // Advanced overloads preserve the original explicit Result/output API.
    Result readEncoder(EncoderPosition& position);                    // 0x30
    Result readPulseCount(int32_t& pulses);                           // 0x33
    Result readAngleErrorRaw(int16_t& counts);                        // 0x39
    Result readAngleErrorDeg(double& angle);                        // Native sign, uncorrected.
    Result readEnableStatus(bool& enabled);                          // 0x3A
    Result releaseStall();                                          // 0x3D
    Result readStallStatus(bool& stalled);                           // 0x3E
    Result calibrateEncoder(uint32_t timeoutUs = 60000000UL);         // 0x80; unload motor first!
    Result setMotorType(MotorType type);                             // 0x81
    Result setMode(Mode mode);                                       // 0x82
    Result setOpenLoopCurrent(uint16_t milliamps);                    // 0x83, 200 mA increments.
    Result setMicrosteps(uint16_t microsteps);                       // 0x84, 1..255 documented.
    Result setEnableMode(EnableMode mode);                           // 0x85
    Result setDirection(Direction direction);                        // 0x86
    Result setScreenAutoOff(bool enabled);                           // 0x87
    Result setStallProtection(bool enabled);                         // 0x88
    Result setInterpolation(bool enabled);                           // 0x89
    Result setDriverBaudRate(uint32_t baud);                          // 0x8A, then rebind host.
    Result setDriverAddress(uint8_t address);                        // 0x8B, then rebind host.
    Result restoreDefaults();                                       // 0x3F; power cycle required.
    Result setZeroMode(ZeroMode mode);                               // 0x90
    Result storeZeroPosition();                                     // 0x91
    Result setZeroSpeed(uint8_t speedGear);                           // 0x92, 0..4.
    Result setZeroDirection(Direction direction);                    // 0x93
    Result goToZero(uint32_t timeoutUs = 60000000UL);                  // 0x94; can move motor.
    Result setPositionKp(uint16_t kp);                               // 0xA1
    Result setPositionKi(uint16_t ki);                               // 0xA2
    Result setPositionKd(uint16_t kd);                               // 0xA3
    Result setDriverAcceleration(uint16_t raw);                      // 0xA4, NOT steps/s^2.
    Result setMaxTorque(uint16_t raw);                               // 0xA5, 0..1200.
    Result uartEnable(bool enabled);                                 // 0xF3
    Result uartRun(Direction direction, uint8_t speedGear);          // 0xF6, 1..127.
    Result uartStop();                                              // 0xF7
    Result uartSaveSpeedOnPowerUp();                                 // 0xFF C8; may cause auto-motion!
    Result uartClearSpeedOnPowerUp();                                // 0xFF CA.
    Result uartMove(Direction direction, uint8_t speedGear,
                    uint32_t pulses);                               // 0xFD; returns on start ACK.
    UartMoveState uartMoveState() const { return _uartMoveState; }    // Completion parsed by update().
    bool uartContinuousRunning() const { return _uartContinuous; }

    // Older V1.1 wiki command, absent from the V1.1.2 PDF. Firmware-dependent.
    Result readLegacyShaftAngleRaw(int32_t& counts);                  // 0x36

private:
    enum class Owner : uint8_t { None, Manual, Feedback };
    Servo42CSerial& _serial;
    AccelStepper _stepper;
    int16_t _stepPin, _dirPin, _enPin, _rxPin = NoPin, _txPin = NoPin;
    bool _started = false, _managedPort = false, _stepEnabled = false;
    bool _activeLow = true, _manual = false, _customFeedbackTimeout = false;
    uint8_t _address = 0xE0;
    uint32_t _baud = 38400, _stepsPerRev = 0;
    Mode _mode = Mode::Unknown;
    int8_t _errorSign = 1;
    bool _feedbackRunning = false, _quiet = false;
    uint32_t _periodUs = 2000, _nextPollUs = 0, _quietSince = 0;
    uint32_t _feedbackTimeoutUs = 1500, _commandTimeoutUs = 100000;
    Feedback _feedback;
    FeedbackStats _stats;
    Result _feedbackResult = Result::NotStarted;
    Result _lastReadResult = Result::NotStarted;
    Owner _owner = Owner::None;
    uint8_t _rx[8] = {}, _reply[6] = {}, _rxCount = 0, _expected = 0, _command = 0;
    uint8_t _alternateAddress = 0;
    uint32_t _requestUs = 0, _firstRxUs = 0, _timeoutUs = 0;
    long _firstRxSteps = 0;
    Result _manualResult = Result::NotStarted;
    uint8_t _event[3] = {}, _eventCount = 0;
    uint32_t _eventStartUs = 0;
    UartMoveState _uartMoveState = UartMoveState::Idle;
    bool _uartContinuous = false, _uartEnabled = false;

    bool stepPinsPresent() const;
    bool stepMode() const;
    bool configurationAllowed();
    void driveEnable(bool enabled);
    void invalidateFeedback();
    void enterQuiet();
    Result openPort(uint32_t baud, int16_t rxPin, int16_t txPin);
    Result initialize(uint32_t baud, uint8_t address, Mode assumedMode);
    bool canSend(uint8_t length);
    Result send(Owner owner, uint8_t command, const uint8_t* payload,
                uint8_t length, uint8_t expectedData, uint32_t timeoutUs,
                uint8_t alternateAddress = 0);
    void serviceSerial();
    void processByte(uint8_t byte);
    void finish(Result result);
    void processEvent(uint8_t byte);
    void processMotionStatus(uint8_t status);
    void waitTick();
    Result transaction(uint8_t command, const uint8_t* payload, uint8_t length,
                       uint8_t expectedData, uint32_t timeoutUs = 0,
                       uint8_t alternateAddress = 0);
    Result ack(uint8_t command, const uint8_t* payload = nullptr, uint8_t length = 0,
               uint32_t timeoutUs = 0);
    Result configByte(uint8_t command, uint8_t value);
    Result configWord(uint8_t command, uint16_t value);
    static uint8_t checksum(const uint8_t* data, uint8_t length);
    static uint16_t readU16(const uint8_t* data);
    static int16_t readI16(const uint8_t* data);
    static uint32_t readU32(const uint8_t* data);
    static int32_t readI32(const uint8_t* data);
    static uint8_t baudCode(uint32_t baud);
    static bool validMode(Mode mode);
    static bool validDirection(Direction direction);
};

#endif
