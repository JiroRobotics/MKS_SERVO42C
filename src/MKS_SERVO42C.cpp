#include "MKS_SERVO42C.h"
#include <math.h>
#include <limits.h>
#include <string.h>

constexpr int16_t MKS_SERVO42C::NoPin;

namespace {
constexpr uint32_t QuietUs = 10000;
constexpr uint32_t ReadyTimeoutUs = 250000;
constexpr uint32_t MaxTimeoutUs = 120000000;
constexpr double DegreesPerCount = 360.0 / 65536.0;

bool validPin(int16_t pin) { return pin >= 0 && pin <= 255; }
bool validAddress(uint8_t address) { return address >= 0xE0 && address <= 0xE9; }
bool validTimeout(uint32_t us) { return us > 0 && us <= MaxTimeoutUs; }
uint32_t defaultFeedbackTimeout(uint32_t baud) {
    // At 115200 this is 1500 us, matching the measured setup.
    const uint32_t wireUs = (70000000UL + baud - 1) / baud;
    const uint32_t timeout = wireUs + 800;
    return timeout < 1500 ? 1500 : timeout;
}
bool uncertain(MKS_SERVO42C::Result r) {
    return r == MKS_SERVO42C::Result::Timeout ||
           r == MKS_SERVO42C::Result::ChecksumError ||
           r == MKS_SERVO42C::Result::WriteError ||
           r == MKS_SERVO42C::Result::UnexpectedResponse;
}
}

MKS_SERVO42C::MKS_SERVO42C(Servo42CSerial& serial, int16_t stepPin,
                           int16_t dirPin, int16_t enablePin)
    : _serial(serial),
      _stepper(AccelStepper::DRIVER, validPin(stepPin) ? uint8_t(stepPin) : 0,
               validPin(dirPin) ? uint8_t(dirPin) : 0, 0, 0, false),
      _stepPin(stepPin), _dirPin(dirPin), _enPin(enablePin) {}

bool MKS_SERVO42C::validMode(Mode mode) { return uint8_t(mode) <= 2; }
bool MKS_SERVO42C::validDirection(Direction dir) { return uint8_t(dir) <= 1; }

uint8_t MKS_SERVO42C::baudCode(uint32_t baud) {
    switch (baud) {
        case 9600: return 1; case 19200: return 2; case 25000: return 3;
        case 38400: return 4; case 57600: return 5; case 115200: return 6;
        default: return 0;
    }
}

MKS_SERVO42C::Result MKS_SERVO42C::openPort(uint32_t baud, int16_t rxPin, int16_t txPin) {
    if ((rxPin != NoPin && !validPin(rxPin)) || (txPin != NoPin && !validPin(txPin)) ||
        (rxPin != NoPin && rxPin == txPin)) return Result::InvalidArgument;
#if defined(TEENSYDUINO)
    if (rxPin != NoPin) _serial.setRX(uint8_t(rxPin));
    if (txPin != NoPin) _serial.setTX(uint8_t(txPin));
    _serial.begin(baud);
#elif defined(ARDUINO_ARCH_ESP32)
    if (rxPin > 127 || txPin > 127) return Result::InvalidArgument;
    _serial.begin(baud, SERIAL_8N1, int8_t(rxPin), int8_t(txPin));
#else
    if (rxPin != NoPin || txPin != NoPin) return Result::UnsupportedPins;
    _serial.begin(baud);
#endif
    return Result::Ok;
}

MKS_SERVO42C::Result MKS_SERVO42C::initialize(uint32_t baud, uint8_t address, Mode assumedMode) {
    if (!baudCode(baud) || !validAddress(address) ||
        (!validMode(assumedMode) && assumedMode != Mode::Unknown))
        return Result::InvalidArgument;
    if ((_stepPin != NoPin || _dirPin != NoPin) && !stepPinsPresent())
        return Result::InvalidArgument;
    if (_enPin != NoPin && (!validPin(_enPin) || _enPin == _stepPin || _enPin == _dirPin))
        return Result::InvalidArgument;
    _baud = baud;
    if (!_customFeedbackTimeout) _feedbackTimeoutUs = defaultFeedbackTimeout(baud);
    _address = address;
    _mode = assumedMode;
    _owner = Owner::None;
    _rxCount = _eventCount = 0;
    _uartMoveState = UartMoveState::Idle;
    _uartContinuous = _uartEnabled = false;
    _feedbackRunning = _manual = false;
    _feedback = Feedback();
    _stats = FeedbackStats();
    _feedbackResult = Result::NotStarted;
    _lastReadResult = Result::NotStarted;
    _stepEnabled = false;
    if (validPin(_enPin)) {
        driveEnable(false); // Preload the inactive level before setting output mode.
        pinMode(uint8_t(_enPin), OUTPUT);
    }
    if (stepPinsPresent()) {
        _stepper.enableOutputs();
        _stepper.setMinPulseWidth(5);
        _stepper.setCurrentPosition(0);
    }
    // Discard any old responses before sending new commands.
    enterQuiet();
    _started = true;
    return Result::Ok;
}

MKS_SERVO42C::Result MKS_SERVO42C::begin(uint32_t baud, uint8_t address,
                                        int16_t rxPin, int16_t txPin, Mode assumedMode) {
    if (!baudCode(baud) || !validAddress(address) ||
        (!validMode(assumedMode) && assumedMode != Mode::Unknown))
        return Result::InvalidArgument;
    if (_started && (_stepEnabled || _uartEnabled || _uartContinuous ||
                     _uartMoveState == UartMoveState::Running || _manual))
        return Result::Busy;
    Result result = openPort(baud, rxPin, txPin);
    if (result != Result::Ok) return result;
    _rxPin = rxPin;
    _txPin = txPin;
    _managedPort = true;
    return initialize(baud, address, assumedMode);
}

MKS_SERVO42C::Result MKS_SERVO42C::beginAttached(uint32_t baud, uint8_t address, Mode assumedMode) {
    if (_started && (_stepEnabled || _uartEnabled || _uartContinuous ||
                     _uartMoveState == UartMoveState::Running || _manual))
        return Result::Busy;
    Result r = initialize(baud, address, assumedMode);
    if (r == Result::Ok) { _managedPort = false; _rxPin = _txPin = NoPin; }
    return r;
}

const char* MKS_SERVO42C::resultName(Result r) {
    switch (r) {
        case Result::Ok: return "OK"; case Result::NotStarted: return "Not started";
        case Result::InvalidArgument: return "Invalid argument";
        case Result::UnsupportedPins: return "UART pin remapping unsupported";
        case Result::WrongMode: return "Wrong mode"; case Result::Busy: return "Busy";
        case Result::Timeout: return "Timeout"; case Result::ChecksumError: return "Checksum error";
        case Result::Rejected: return "Driver rejected command";
        case Result::UnexpectedResponse: return "Unexpected response";
        case Result::WriteError: return "UART write failed";
        case Result::ReconnectRequired: return "Reconnect required";
    }
    return "Unknown result";
}

bool MKS_SERVO42C::stepPinsPresent() const {
    return validPin(_stepPin) && validPin(_dirPin) && _stepPin != _dirPin;
}
bool MKS_SERVO42C::stepMode() const { return _mode == Mode::VFOC || _mode == Mode::OpenLoop; }
bool MKS_SERVO42C::configurationAllowed() {
    return !isMoving() && !_uartContinuous && _uartMoveState != UartMoveState::Running &&
           _uartMoveState != UartMoveState::Unknown;
}
void MKS_SERVO42C::driveEnable(bool enabled) {
    if (validPin(_enPin)) digitalWrite(uint8_t(_enPin), (enabled != _activeLow) ? HIGH : LOW);
}

bool MKS_SERVO42C::setMaxSpeed(float value) {
    if (!isfinite(value) || value <= 0) return false;
    _stepper.setMaxSpeed(value);
    return true;
}
bool MKS_SERVO42C::setAcceleration(float value) {
    if (!isfinite(value) || value <= 0) return false;
    _stepper.setAcceleration(value);
    return true;
}
bool MKS_SERVO42C::setMinPulseWidth(uint16_t value) {
    if (!value) return false;
    _stepper.setMinPulseWidth(value);
    return true;
}
bool MKS_SERVO42C::enableStepDir() {
    if (!_started || !stepPinsPresent() || !stepMode()) return false;
    driveEnable(true);
    _stepEnabled = true;
    return true;
}
void MKS_SERVO42C::disableStepDir() {
    _stepEnabled = false;
    _stepper.setCurrentPosition(_stepper.currentPosition());
    driveEnable(false);
    stopFeedback();
}
bool MKS_SERVO42C::setLocalEnablePolarity(bool activeLow) {
    if (_stepEnabled || _uartEnabled) return false;
    _activeLow = activeLow;
    if (_started) driveEnable(false);
    return true;
}
bool MKS_SERVO42C::moveTo(long value) {
    if (!_started || !_stepEnabled || !stepMode() || value > INT32_MAX || value < INT32_MIN) return false;
    // AccelStepper uses signed long subtraction internally.
    const int64_t delta = int64_t(value) - _stepper.currentPosition();
    if (delta > INT32_MAX || delta < -INT32_MAX) return false;
    _stepper.moveTo(value);
    return true;
}
bool MKS_SERVO42C::move(long delta) {
    if (delta > INT32_MAX || delta < INT32_MIN) return false;
    const int64_t target = int64_t(_stepper.currentPosition()) + delta;
    if (target > INT32_MAX || target < INT32_MIN) return false;
    return moveTo(long(target));
}
bool MKS_SERVO42C::stop() {
    if (!_stepEnabled || !stepMode()) return false;
    _stepper.stop();
    return true;
}
bool MKS_SERVO42C::setCurrentPosition(long steps) {
    if (steps > INT32_MAX || steps < INT32_MIN || isMoving() ||
        _feedbackRunning || _owner == Owner::Feedback) return false;
    _stepper.setCurrentPosition(steps);
    invalidateFeedback();
    return true;
}
long MKS_SERVO42C::currentPosition() { return _stepper.currentPosition(); }
long MKS_SERVO42C::targetPosition() { return _stepper.targetPosition(); }
long MKS_SERVO42C::distanceToGo() { return _stepper.distanceToGo(); }
float MKS_SERVO42C::speed() { return _stepper.speed(); }
bool MKS_SERVO42C::isMoving() { return _stepper.distanceToGo() != 0 || _stepper.speed() != 0; }

bool MKS_SERVO42C::setStepsPerRevolution(uint32_t value) {
    if (!value || isMoving() || _feedbackRunning || _owner == Owner::Feedback) return false;
    _stepsPerRev = value;
    invalidateFeedback();
    return true;
}
double MKS_SERVO42C::setpointAngleDeg() {
    return _stepsPerRev ? double(currentPosition()) * 360.0 / _stepsPerRev : NAN;
}
bool MKS_SERVO42C::setErrorSign(int8_t sign) {
    if ((sign != 1 && sign != -1) || _feedbackRunning || _owner == Owner::Feedback) return false;
    _errorSign = sign;
    invalidateFeedback();
    return true;
}
bool MKS_SERVO42C::setFeedbackTimeoutUs(uint32_t timeoutUs) {
    if (!validTimeout(timeoutUs) || _owner == Owner::Feedback) return false;
    _feedbackTimeoutUs = timeoutUs;
    _customFeedbackTimeout = true;
    return true;
}
bool MKS_SERVO42C::startFeedback(float hz) {
    if (!_started || _mode != Mode::VFOC || !_stepEnabled || !stepPinsPresent() || !_stepsPerRev ||
        !isfinite(hz) || hz <= 0 || _owner == Owner::Feedback) return false;
    const double period = 1000000.0 / hz;
    // 3 request and 4 reply bytes, each 10 bits for 8N1, plus driver processing.
    const double wireTimeUs = 70000000.0 / _baud;
    if (period <= wireTimeUs || _feedbackTimeoutUs <= wireTimeUs || period > 2147483647.0) return false;
    _periodUs = uint32_t(period + 0.5);
    _nextPollUs = micros();
    _feedbackRunning = true;
    invalidateFeedback();
    _feedbackResult = Result::Busy;
    return true;
}
void MKS_SERVO42C::invalidateFeedback() { _feedback.valid = false; }
void MKS_SERVO42C::stopFeedback() {
    _feedbackRunning = false;
    invalidateFeedback();
}
bool MKS_SERVO42C::feedbackFresh(uint32_t maxAgeUs) const {
    return _feedback.valid && uint32_t(micros() - _feedback.sampleUs) <= maxAgeUs;
}
double MKS_SERVO42C::rotorAngleDeg(uint32_t maxAgeUs) const {
    return feedbackFresh(maxAgeUs) ? _feedback.rotorDeg : NAN;
}
double MKS_SERVO42C::sampledSetpointAngleDeg(uint32_t maxAgeUs) const {
    return feedbackFresh(maxAgeUs) ? _feedback.setpointDeg : NAN;
}
double MKS_SERVO42C::angleErrorDeg(uint32_t maxAgeUs) const {
    return feedbackFresh(maxAgeUs) ? _feedback.errorDeg : NAN;
}
bool MKS_SERVO42C::setCommandTimeoutUs(uint32_t timeoutUs) {
    if (!validTimeout(timeoutUs)) return false;
    _commandTimeoutUs = timeoutUs;
    return true;
}

// ---------------- Shared UART transport ----------------

uint8_t MKS_SERVO42C::checksum(const uint8_t* data, uint8_t len) {
    uint8_t sum = 0;
    while (len--) sum += *data++;
    return sum;
}
uint16_t MKS_SERVO42C::readU16(const uint8_t* p) {
    return (uint16_t(p[0]) << 8) | p[1];
}
int16_t MKS_SERVO42C::readI16(const uint8_t* p) {
    uint16_t u = readU16(p);
    return int16_t(u >= 0x8000u ? int32_t(u) - 65536 : int32_t(u));
}
uint32_t MKS_SERVO42C::readU32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
}
int32_t MKS_SERVO42C::readI32(const uint8_t* p) {
    uint32_t u = readU32(p);
    return int32_t(u >= 0x80000000UL ? int64_t(u) - 4294967296LL : int64_t(u));
}
void MKS_SERVO42C::enterQuiet() { _quiet = true; _quietSince = micros(); }

bool MKS_SERVO42C::canSend(uint8_t length) {
    return _owner == Owner::None && !_quiet && !_eventCount &&
           !_serial.available() && _serial.availableForWrite() >= length;
}

MKS_SERVO42C::Result MKS_SERVO42C::send(Owner owner, uint8_t command, const uint8_t* payload,
                                      uint8_t length, uint8_t expectedData, uint32_t timeoutUs,
                                      uint8_t alternateAddress) {
    if (length > 5 || expectedData > 6) return Result::InvalidArgument;
    if (!canSend(length + 3)) return Result::Busy;
    uint8_t frame[8] = {_address, command};
    for (uint8_t i = 0; i < length; ++i) frame[2 + i] = payload[i];
    frame[2 + length] = checksum(frame, 2 + length);
    _owner = owner;
    _command = command;
    _expected = expectedData + 2;
    _rxCount = 0;
    _alternateAddress = alternateAddress;
    _requestUs = micros();
    _timeoutUs = timeoutUs;
    if (_serial.write(frame, length + 3) != size_t(length + 3)) {
        finish(Result::WriteError);
        return Result::WriteError;
    }
    return Result::Ok;
}

void MKS_SERVO42C::processMotionStatus(uint8_t status) {
    if (status == 2) _uartMoveState = UartMoveState::Complete;
    else if (status == 0) _uartMoveState = UartMoveState::Failed;
    else if (status == 1) _uartMoveState = UartMoveState::Running;
    else _uartMoveState = UartMoveState::Unknown;
}

// 0xFD sends a second status frame asynchronously. Do not let another
// ordinary command consume that frame as its own response.
void MKS_SERVO42C::processEvent(uint8_t b) {
    if (_uartMoveState != UartMoveState::Running &&
        _uartMoveState != UartMoveState::Unknown) {
        enterQuiet();
        return;
    }
    if (!_eventCount) {
        if (b != _address) { enterQuiet(); return; }
        _eventStartUs = micros();
    }
    _event[_eventCount++] = b;
    if (_eventCount == 3) {
        if (checksum(_event, 2) == _event[2]) processMotionStatus(_event[1]);
        else _uartMoveState = UartMoveState::Unknown;
        _eventCount = 0;
    }
}

void MKS_SERVO42C::processByte(uint8_t b) {
    if (_owner == Owner::None) { processEvent(b); return; }
    if (_rxCount == 0) {
        if (b != _address && (!_alternateAddress || b != _alternateAddress)) return;
        _firstRxUs = micros();
        _firstRxSteps = currentPosition();
    }
    _rx[_rxCount++] = b;
    if (_rxCount != _expected) return;
    if (checksum(_rx, _expected - 1) != _rx[_expected - 1]) {
        finish(Result::ChecksumError);
        return;
    }
    // A finite move may complete just before an explicit stop/disable ACK.
    if (_owner == Owner::Manual && _expected == 3 &&
        (_uartMoveState == UartMoveState::Running || _uartMoveState == UartMoveState::Unknown) &&
        (_command == 0xF7 || _command == 0xF3) && _rx[1] == 2) {
        processMotionStatus(2);
        _rxCount = 0;
        return;
    }
    finish(Result::Ok);
}

void MKS_SERVO42C::finish(Result result) {
    const Owner finished = _owner;
    _owner = Owner::None;
    if (finished == Owner::Feedback) {
        _feedbackResult = result;
        if (result == Result::Ok && _feedbackRunning && _mode == Mode::VFOC && _stepsPerRev) {
            _feedback.rawError = readI16(_rx + 1);
            _feedback.requestUs = _requestUs;
            _feedback.sampleUs = _firstRxUs;
            _feedback.receivedUs = micros();
            _feedback.setpointSteps = _firstRxSteps;
            _feedback.setpointDeg = double(_firstRxSteps) * 360.0 / _stepsPerRev;
            _feedback.errorDeg = _errorSign * double(_feedback.rawError) * DegreesPerCount;
            _feedback.rotorDeg = _feedback.setpointDeg - _feedback.errorDeg;
            ++_feedback.sequence;
            ++_stats.valid;
            _feedback.valid = true;
        } else {
            invalidateFeedback();
            if (result == Result::Timeout) ++_stats.timeouts;
            if (result == Result::ChecksumError) ++_stats.checksumErrors;
        }
    } else if (finished == Owner::Manual) {
        _manualResult = result;
        if (result == Result::Ok) {
            memcpy(_reply, _rx + 1, _expected - 2);
            // Set the async state immediately: completion can already be in the buffer.
            if (_command == 0xFD) processMotionStatus(_reply[0]);
        } else if (_command == 0xFD) {
            // The command might have been executed even without a valid reply.
            _uartMoveState = UartMoveState::Unknown;
        }
    }
    _rxCount = 0;
    if (result != Result::Ok) enterQuiet();
}

void MKS_SERVO42C::serviceSerial() {
    const uint32_t now = micros();
    if (_owner != Owner::None && uint32_t(now - _requestUs) >= _timeoutUs)
        finish(Result::Timeout);
    if (_eventCount && uint32_t(now - _eventStartUs) >= _commandTimeoutUs) {
        _eventCount = 0;
        _uartMoveState = UartMoveState::Unknown;
        enterQuiet();
    }
    // Bound the work per call even if the input is noisy.
    for (uint8_t i = 0; i < 16 && _serial.available(); ++i) {
        int b = _serial.read();
        if (b >= 0) processByte(uint8_t(b));
    }
    if (_quiet && uint32_t(micros() - _quietSince) >= QuietUs) _quiet = false;
}

void MKS_SERVO42C::update() {
    if (!_started) return;
    if (_stepEnabled && stepMode()) _stepper.run();
    serviceSerial();
    if (!_feedbackRunning || _manual || _mode != Mode::VFOC) return;
    const uint32_t now = micros();
    if (int32_t(now - _nextPollUs) < 0) return;
    const uint32_t periods = (now - _nextPollUs) / _periodUs + 1;
    _nextPollUs += periods * _periodUs; // Skip missed deadlines; do not send catch-up bursts.
    _stats.missed += periods - 1;
    if (!canSend(3)) { ++_stats.missed; return; }
    ++_stats.requests;
    send(Owner::Feedback, 0x39, nullptr, 0, 2, _feedbackTimeoutUs);
}

void MKS_SERVO42C::waitTick() {
    update();
    // These are synchronous command wrappers, not the fast worker.
    // Allow the platform scheduler to run when no STEP pulses are needed.
    if (!isMoving()) delay(1);
}

MKS_SERVO42C::Result MKS_SERVO42C::transaction(uint8_t cmd, const uint8_t* payload,
                                              uint8_t len, uint8_t expected,
                                              uint32_t timeoutUs, uint8_t alternate) {
    if (!_started) return Result::NotStarted;
    if (_manual) return Result::Busy;
    if (len > 5 || expected > 6 || (len && !payload)) return Result::InvalidArgument;
    if (!timeoutUs) timeoutUs = _commandTimeoutUs;
    if (!validTimeout(timeoutUs)) return Result::InvalidArgument;
    const bool stopCommand = cmd == 0xF7 || (cmd == 0xF3 && len == 1 && payload[0] == 0);
    if ((_uartMoveState == UartMoveState::Running || _uartMoveState == UartMoveState::Unknown)
        && !stopCommand) return Result::Busy;

    _manual = true;
    const uint32_t start = micros();
    while (!canSend(len + 3)) {
        if (uint32_t(micros() - start) >= ReadyTimeoutUs) {
            _manual = false;
            return Result::Busy;
        }
        waitTick();
    }
    Result r = send(Owner::Manual, cmd, payload, len, expected, timeoutUs, alternate);
    if (r == Result::Ok) {
        while (_owner != Owner::None) waitTick();
        r = _manualResult;
    }
    _manual = false;
    // Restart the periodic schedule rather than counting a deliberate pause as misses.
    _nextPollUs = micros() + _periodUs;
    return r;
}

MKS_SERVO42C::Result MKS_SERVO42C::ack(uint8_t cmd, const uint8_t* p,
                                      uint8_t n, uint32_t timeout) {
    Result r = transaction(cmd, p, n, 1, timeout);
    if (r != Result::Ok) return r;
    if (_reply[0] == 1) return Result::Ok;
    if (_reply[0] == 0 || (cmd == 0x80 && _reply[0] == 2)) return Result::Rejected;
    return Result::UnexpectedResponse;
}
MKS_SERVO42C::Result MKS_SERVO42C::configByte(uint8_t cmd, uint8_t value) {
    if (!configurationAllowed()) return Result::Busy;
    return ack(cmd, &value, 1);
}
MKS_SERVO42C::Result MKS_SERVO42C::configWord(uint8_t cmd, uint16_t value) {
    if (!configurationAllowed()) return Result::Busy;
    uint8_t p[] = {uint8_t(value >> 8), uint8_t(value)};
    return ack(cmd, p, 2);
}

// ---------------- Parameter reads ----------------

// Convenience methods return measurements directly. The detailed overloads
// below still provide an explicit result and leave the output unchanged on error.
double MKS_SERVO42C::readEncoderAngleDeg() {
    EncoderPosition position;
    return readEncoder(position) == Result::Ok ? position.toDegrees() : NAN;
}
int64_t MKS_SERVO42C::readEncoderCounts() {
    EncoderPosition position;
    return readEncoder(position) == Result::Ok ? position.counts() : 0;
}
int32_t MKS_SERVO42C::readPulseCount() {
    int32_t value = 0;
    readPulseCount(value);
    return value;
}
int16_t MKS_SERVO42C::readAngleErrorRaw() {
    int16_t value = 0;
    readAngleErrorRaw(value);
    return value;
}
double MKS_SERVO42C::readAngleErrorDeg() {
    double value = NAN;
    readAngleErrorDeg(value);
    return value;
}
bool MKS_SERVO42C::readEnableStatus() {
    bool value = false;
    readEnableStatus(value);
    return value;
}
bool MKS_SERVO42C::readStallStatus() {
    bool value = false;
    readStallStatus(value);
    return value;
}
int32_t MKS_SERVO42C::readLegacyShaftAngleRaw() {
    int32_t value = 0;
    readLegacyShaftAngleRaw(value);
    return value;
}

MKS_SERVO42C::Result MKS_SERVO42C::readEncoder(EncoderPosition& pos) {
    Result r = transaction(0x30, nullptr, 0, 6);
    if (r == Result::Ok) { pos.turns = readI32(_reply); pos.phase = readU16(_reply+4); }
    return _lastReadResult = r;
}
MKS_SERVO42C::Result MKS_SERVO42C::readPulseCount(int32_t& pulses) {
    Result r = transaction(0x33, nullptr, 0, 4);
    if (r == Result::Ok) pulses = readI32(_reply);
    return _lastReadResult = r;
}
MKS_SERVO42C::Result MKS_SERVO42C::readLegacyShaftAngleRaw(int32_t& counts) {
    Result r = transaction(0x36, nullptr, 0, 4);
    if (r == Result::Ok) counts = readI32(_reply);
    return _lastReadResult = r;
}
MKS_SERVO42C::Result MKS_SERVO42C::readAngleErrorRaw(int16_t& counts) {
    Result r = transaction(0x39, nullptr, 0, 2);
    if (r == Result::Ok) counts = readI16(_reply);
    return _lastReadResult = r;
}
MKS_SERVO42C::Result MKS_SERVO42C::readAngleErrorDeg(double& angle) {
    int16_t counts;
    Result r = readAngleErrorRaw(counts);
    if (r == Result::Ok) angle = double(counts) * DegreesPerCount;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::readEnableStatus(bool& enabled) {
    Result r = transaction(0x3A, nullptr, 0, 1);
    if (r != Result::Ok) return _lastReadResult = r;
    if (_reply[0] != 1 && _reply[0] != 2) return _lastReadResult = Result::UnexpectedResponse;
    enabled = _reply[0] == 1;
    return _lastReadResult = Result::Ok;
}
MKS_SERVO42C::Result MKS_SERVO42C::releaseStall() { return ack(0x3D); }
MKS_SERVO42C::Result MKS_SERVO42C::readStallStatus(bool& stalled) {
    Result r = transaction(0x3E, nullptr, 0, 1);
    if (r != Result::Ok) return _lastReadResult = r;
    if (_reply[0] != 1 && _reply[0] != 2) return _lastReadResult = Result::UnexpectedResponse;
    stalled = _reply[0] == 1;
    return _lastReadResult = Result::Ok;
}

// ---------------- Driver settings ----------------

MKS_SERVO42C::Result MKS_SERVO42C::calibrateEncoder(uint32_t timeout) {
    if (!configurationAllowed() || _stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    const uint8_t p = 0;
    return ack(0x80, &p, 1, timeout);
}
MKS_SERVO42C::Result MKS_SERVO42C::setMotorType(MotorType type) {
    if (uint8_t(type) > 1) return Result::InvalidArgument;
    if (_stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    Result r = configByte(0x81, uint8_t(type));
    if (r == Result::Ok || uncertain(r)) _stepsPerRev = 0;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::setMode(Mode mode) {
    if (!validMode(mode)) return Result::InvalidArgument;
    if (!configurationAllowed() || _stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    Result r = configByte(0x82, uint8_t(mode));
    if (r == Result::Ok) _mode = mode;
    else if (uncertain(r)) _mode = Mode::Unknown;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::setOpenLoopCurrent(uint16_t ma) {
    if (ma > 3000 || ma % 200) return Result::InvalidArgument;
    return configByte(0x83, uint8_t(ma / 200));
}
MKS_SERVO42C::Result MKS_SERVO42C::setMicrosteps(uint16_t value) {
    // The PDF specifies a one-byte field; it does not define 256's encoding.
    if (!value || value > 255) return Result::InvalidArgument;
    if (_stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    Result r = configByte(0x84, uint8_t(value));
    if (r == Result::Ok || uncertain(r)) _stepsPerRev = 0;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::setEnableMode(EnableMode mode) {
    if (uint8_t(mode) > 2) return Result::InvalidArgument;
    if (_stepEnabled || _uartEnabled) return Result::Busy;
    Result r = configByte(0x85, uint8_t(mode));
    if (r == Result::Ok) {
        if (mode != EnableMode::Always) _activeLow = mode == EnableMode::ActiveLow;
        driveEnable(false);
    }
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::setDirection(Direction dir) {
    if (!validDirection(dir)) return Result::InvalidArgument;
    if (_stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    return configByte(0x86, uint8_t(dir));
}
MKS_SERVO42C::Result MKS_SERVO42C::setScreenAutoOff(bool b) { return configByte(0x87, b); }
MKS_SERVO42C::Result MKS_SERVO42C::setStallProtection(bool b) { return configByte(0x88, b); }
MKS_SERVO42C::Result MKS_SERVO42C::setInterpolation(bool b) { return configByte(0x89, b); }

MKS_SERVO42C::Result MKS_SERVO42C::setDriverBaudRate(uint32_t baud) {
    uint8_t code = baudCode(baud);
    if (!code) return Result::InvalidArgument;
    if (!configurationAllowed() || _stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    Result r = ack(0x8A, &code, 1);
    if (r == Result::Ok) {
        _baud = baud;
        if (!_customFeedbackTimeout) _feedbackTimeoutUs = defaultFeedbackTimeout(baud);
        if (!_managedPort) {
            _started = false;
            return Result::ReconnectRequired;
        }
        _serial.end();
        r = openPort(baud, _rxPin, _txPin);
        if (r != Result::Ok) _started = false;
        enterQuiet();
    } else if (r == Result::Timeout || r == Result::ChecksumError || r == Result::WriteError ||
               r == Result::UnexpectedResponse) {
        // The driver may have changed baud before its ACK was received.
        _started = false;
    }
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::setDriverAddress(uint8_t address) {
    if (!validAddress(address)) return Result::InvalidArgument;
    if (!configurationAllowed() || _stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    uint8_t p = address - 0xE0;
    Result r = transaction(0x8B, &p, 1, 1, 0, address);
    if (r == Result::Ok) {
        if (_reply[0] == 1) { _address = address; enterQuiet(); }
        else if (_reply[0] == 0) r = Result::Rejected;
        else r = Result::UnexpectedResponse;
    }
    if (r == Result::Timeout || r == Result::ChecksumError || r == Result::WriteError ||
        r == Result::UnexpectedResponse) _started = false;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::restoreDefaults() {
    if (!configurationAllowed() || _stepEnabled || _uartEnabled) return Result::Busy;
    stopFeedback();
    Result r = ack(0x3F);
    if (r == Result::Ok || r == Result::Timeout || r == Result::ChecksumError ||
        r == Result::WriteError || r == Result::UnexpectedResponse) {
        _started = false;
        _mode = Mode::Unknown;
        _stepsPerRev = 0;
    }
    return r;
}

// ---------------- Zero position and internal controller ----------------

MKS_SERVO42C::Result MKS_SERVO42C::setZeroMode(ZeroMode mode) {
    if (uint8_t(mode) > 2) return Result::InvalidArgument;
    return configByte(0x90, uint8_t(mode));
}
MKS_SERVO42C::Result MKS_SERVO42C::storeZeroPosition() { return configByte(0x91, 0); }
MKS_SERVO42C::Result MKS_SERVO42C::setZeroSpeed(uint8_t gear) {
    if (gear > 4) return Result::InvalidArgument;
    return configByte(0x92, gear);
}
MKS_SERVO42C::Result MKS_SERVO42C::setZeroDirection(Direction dir) {
    if (!validDirection(dir)) return Result::InvalidArgument;
    return configByte(0x93, uint8_t(dir));
}
MKS_SERVO42C::Result MKS_SERVO42C::goToZero(uint32_t timeout) {
    if (!configurationAllowed()) return Result::Busy;
    // The driver can move independently of the host pulse counter.
    stopFeedback();
    const uint8_t p = 0;
    return ack(0x94, &p, 1, timeout);
}
MKS_SERVO42C::Result MKS_SERVO42C::setPositionKp(uint16_t v) { return configWord(0xA1, v); }
MKS_SERVO42C::Result MKS_SERVO42C::setPositionKi(uint16_t v) { return configWord(0xA2, v); }
MKS_SERVO42C::Result MKS_SERVO42C::setPositionKd(uint16_t v) { return configWord(0xA3, v); }
MKS_SERVO42C::Result MKS_SERVO42C::setDriverAcceleration(uint16_t v) { return configWord(0xA4, v); }
MKS_SERVO42C::Result MKS_SERVO42C::setMaxTorque(uint16_t v) {
    if (v > 1200) return Result::InvalidArgument;
    return configWord(0xA5, v);
}

// ---------------- CR_UART motion ----------------

MKS_SERVO42C::Result MKS_SERVO42C::uartEnable(bool enable) {
    if (_mode != Mode::UART) return Result::WrongMode;
    const uint8_t p = enable;
    Result r = ack(0xF3, &p, 1);
    if (enable && uncertain(r)) _uartEnabled = true;
    if (r == Result::Ok) {
        _uartEnabled = enable;
        if (!enable) {
            _uartContinuous = false;
            _uartMoveState = UartMoveState::Stopped;
            enterQuiet();
        }
    }
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::uartRun(Direction dir, uint8_t gear) {
    if (_mode != Mode::UART) return Result::WrongMode;
    if (!validDirection(dir) || !gear || gear > 127) return Result::InvalidArgument;
    if (!_uartEnabled) return Result::Busy;
    const uint8_t p = (uint8_t(dir) << 7) | gear;
    Result r = ack(0xF6, &p, 1);
    if (r == Result::Ok || uncertain(r)) _uartContinuous = true;
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::uartStop() {
    if (_mode != Mode::UART) return Result::WrongMode;
    Result r = ack(0xF7);
    if (r == Result::Ok) {
        _uartContinuous = false;
        _uartMoveState = UartMoveState::Stopped;
        enterQuiet();
    }
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::uartSaveSpeedOnPowerUp() {
    if (_mode != Mode::UART) return Result::WrongMode;
    const uint8_t p = 0xC8;
    Result r = ack(0xFF, &p, 1);
    if (r == Result::Ok) { _uartEnabled = false; _uartContinuous = false; }
    return r;
}
MKS_SERVO42C::Result MKS_SERVO42C::uartClearSpeedOnPowerUp() {
    if (_mode != Mode::UART) return Result::WrongMode;
    const uint8_t p = 0xCA;
    return ack(0xFF, &p, 1);
}
MKS_SERVO42C::Result MKS_SERVO42C::uartMove(Direction dir, uint8_t gear, uint32_t pulses) {
    if (_mode != Mode::UART) return Result::WrongMode;
    if (!validDirection(dir) || !gear || gear > 127 || !pulses) return Result::InvalidArgument;
    if (_uartContinuous || !_uartEnabled) return Result::Busy;
    const uint8_t p[] = {uint8_t((uint8_t(dir) << 7) | gear), uint8_t(pulses >> 24),
                         uint8_t(pulses >> 16), uint8_t(pulses >> 8), uint8_t(pulses)};
    Result r = transaction(0xFD, p, 5, 1);
    if (r != Result::Ok) return r;
    if (_reply[0] == 1 || _reply[0] == 2) return Result::Ok;
    if (_reply[0] == 0) return Result::Rejected;
    return Result::UnexpectedResponse;
}
