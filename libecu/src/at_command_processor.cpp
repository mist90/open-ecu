#include "../include/at_command_processor.hpp"
#include "../include/bldc_controller.hpp"
#include "../include/crc16.hpp"
#include "../include/critical_section.hpp"
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <cmath>

namespace libecu {

namespace {
template<auto Field>
auto readInput(const BldcController& controller) noexcept {
    CriticalSection lock;
    return controller.io().in.*Field;
}

bool parsePiGains(const char* text, float& kp, float& ki) noexcept {
    if (!text) return false;
    char* end = nullptr;
    kp = std::strtof(text, &end);
    if (end == text || *end != ',' || !std::isfinite(kp)) return false;
    const char* second = end + 1;
    ki = std::strtof(second, &end);
    return end != second && *end == '\0' && std::isfinite(ki);
}
} // namespace

AtCommandProcessor::AtCommandProcessor(BldcController* controller) noexcept
    : CommandProcessor(controller),
      state_(ParseState::Idle),
      command_buffer_{},
      cmd_index_(0),
      telemetry_enabled_(true),
      osc_streaming_(false),
      pll_telemetry_enabled_(false),
      hall_telemetry_enabled_(false),
      osc_write_index_(0),
      osc_read_index_(0),
      osc_phase_(OscPhase::Accumulating),
      osc_sample_counter_(0),
      crc_index_(0),
      received_crc_(0) {
}

void AtCommandProcessor::onStarted() noexcept {
    char buffer[96];
    const int length = std::snprintf(buffer, sizeof(buffer), "ECU started, control: %s, PI: %s\n",
                                     CONTROL_PROFILE_NAME, PI_PROFILE_NAME);
    if (length > 0 && static_cast<std::size_t>(length) < sizeof(buffer)) {
        write(buffer, static_cast<std::size_t>(length));
    }
}

void AtCommandProcessor::onControlTick() noexcept {
    if (isTelemetryEnabled()) {
        sendTelemetry();
    }
    if (isPllTelemetryEnabled()) {
        sendPllTelemetry(controller_->getPllInfo());
    }
    if (isHallTelemetryEnabled()) {
        sendHallTelemetry(controller_->getHallInfo());
    }
}

bool AtCommandProcessor::wantsCurrentSample() const noexcept {
    return osc_streaming_ && osc_phase_ == OscPhase::Accumulating;
}

void AtCommandProcessor::process() noexcept {
    while (true) {
        int32_t ch = read();
        if (ch < 0) {
            return;
        }

        char c = static_cast<char>(ch);

        switch (state_) {
        case ParseState::Idle:
            if (c == '\r') {
                break;
            }
            if (c == '\n') {
                break;
            }
            cmd_index_ = 0;
            command_buffer_[cmd_index_++] = c;
            state_ = ParseState::Receiving;
            break;

        case ParseState::Receiving:
            if (c == '\r') {
                break;
            }
            if (c == '\n') {
                command_buffer_[cmd_index_] = '\0';
                state_ = ParseState::CrcParsing;
                break;
            }
            if (c == '*') {
                command_buffer_[cmd_index_] = '\0';
                crc_index_ = 0;
                state_ = ParseState::CrcAccumulating;
                break;
            }
            if (cmd_index_ < MAX_COMMAND_LENGTH - 1) {
                command_buffer_[cmd_index_++] = c;
            } else {
                cmd_index_ = 0;
                state_ = ParseState::Idle;
                sendError();
            }
            break;

        case ParseState::CrcParsing:
            command_buffer_[cmd_index_] = '\0';
            for (std::size_t i = 0; i < cmd_index_; ++i) {
                if (command_buffer_[i] == '*') {
                    command_buffer_[i] = '\0';
                    crc_index_ = 0;
                    state_ = ParseState::CrcAccumulating;
                    break;
                }
            }
            if (state_ == ParseState::CrcParsing) {
                sendError();
                cmd_index_ = 0;
                state_ = ParseState::Idle;
            }
            break;

        case ParseState::CrcAccumulating: {
            if (!isHexChar(c)) {
                sendError();
                cmd_index_ = 0;
                state_ = ParseState::Idle;
                break;
            }

            if (crc_index_ == 0) {
                received_crc_ = 0;
            }
            received_crc_ = static_cast<uint16_t>((received_crc_ << 4) | hexValue(c));
            crc_index_++;

            if (crc_index_ < 4) {
                break;
            }

            const uint16_t received_crc = received_crc_;
            std::size_t cmd_len = std::strlen(command_buffer_);
            uint16_t computed_crc = crc16_compute(
                reinterpret_cast<const uint8_t*>(command_buffer_), cmd_len);

            if (computed_crc != received_crc) {
                sendError();
                cmd_index_ = 0;
                state_ = ParseState::Idle;
                break;
            }

            cmd_index_ = 0;
            processCommand();
            state_ = ParseState::Idle;
            break;
        }

        case ParseState::Execute:
            state_ = ParseState::Idle;
            break;
        }
    }
}

char AtCommandProcessor::hexChar(uint8_t nibble) const noexcept {
    return nibble < 10 ? '0' + nibble : 'A' + nibble - 10;
}

uint8_t AtCommandProcessor::hexValue(char c) const noexcept {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
    return 0xFF;
}

bool AtCommandProcessor::isHexChar(char c) const noexcept {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

void AtCommandProcessor::sendOk() noexcept {
    write("OK\r\n", 4);
}

void AtCommandProcessor::sendError() noexcept {
    write("ERROR\r\n", 7);
}

void AtCommandProcessor::sendResponse(const char* prefix, const char* value) noexcept {
    write("+", 1);
    write(prefix, std::strlen(prefix));
    write(":", 1);
    write(value, std::strlen(value));
    write("\r\n", 2);
}

namespace {

/** Command IDs for AT command dispatch */
enum class CommandId : uint8_t {
    Unknown,
    Spd, Cur, Mode, DMode, Spid, Cpid, PllId, Pll, HStatus, HClear, Ver, Status, Tm, Osc, Maxvals,
    Algo, Fpid, Fang, Acc, PhaseGains
};

CommandId matchCommand(const char* cmd) noexcept {
    if (std::strcmp(cmd, "PHGAIN?") == 0) return CommandId::PhaseGains;
    if (std::strncmp(cmd, "MAXVALS", 7) == 0) return CommandId::Maxvals;
    if (std::strncmp(cmd, "ACC", 3) == 0) return CommandId::Acc;
    if (std::strncmp(cmd, "ALGO", 4) == 0) return CommandId::Algo;
    if (std::strncmp(cmd, "FPID", 4) == 0) return CommandId::Fpid;
    if (std::strncmp(cmd, "FANG", 4) == 0) return CommandId::Fang;
    if (std::strncmp(cmd, "DMODE", 5) == 0) return CommandId::DMode;
    if (std::strncmp(cmd, "HSTATUS", 7) == 0) return CommandId::HStatus;
    if (std::strncmp(cmd, "HCLEAR", 6) == 0) return CommandId::HClear;
    if (std::strncmp(cmd, "STATUS", 6) == 0) return CommandId::Status;
    if (std::strncmp(cmd, "SPID", 4) == 0) return CommandId::Spid;
    if (std::strncmp(cmd, "CPID", 4) == 0) return CommandId::Cpid;
    if (std::strncmp(cmd, "PLLID", 5) == 0) return CommandId::PllId;
    if (std::strncmp(cmd, "SPD", 3) == 0) return CommandId::Spd;
    if (std::strncmp(cmd, "CUR", 3) == 0) return CommandId::Cur;
    if (std::strncmp(cmd, "MODE", 4) == 0) return CommandId::Mode;
    if (std::strncmp(cmd, "VER", 3) == 0) return CommandId::Ver;
    if (std::strncmp(cmd, "TM", 2) == 0) return CommandId::Tm;
    if (std::strncmp(cmd, "OSC", 3) == 0) return CommandId::Osc;
    if (std::strncmp(cmd, "PLL", 3) == 0) return CommandId::Pll;
    return CommandId::Unknown;
}

bool isQuery(const char* cmd) noexcept {
    std::size_t len = std::strlen(cmd);
    return len > 0 && cmd[len - 1] == '?';
}

const char* getValuePtr(const char* cmd) noexcept {
    for (std::size_t i = 0; cmd[i]; i++) {
        if (cmd[i] == '=') return cmd + i + 1;
    }
    return nullptr;
}

float parseFloatParam(const char* str) noexcept {
    if (!str) return 0.0f;
    return std::strtof(str, nullptr);
}

int parseIntParam(const char* str) noexcept {
    if (!str) return 0;
    return static_cast<int>(std::strtol(str, nullptr, 10));
}

} // namespace

void AtCommandProcessor::sendFloatResponse(const char* prefix, float value) noexcept {
    char buf[64];
    int len = std::snprintf(buf, sizeof(buf), "+%s:%.2f\r\n", prefix, value);
    if (len > 0) write(buf, static_cast<std::size_t>(len));
}

void AtCommandProcessor::sendIntResponse(const char* prefix, int value) noexcept {
    char buf[32];
    int len = std::snprintf(buf, sizeof(buf), "+%s:%d\r\n", prefix, value);
    if (len > 0) write(buf, static_cast<std::size_t>(len));
}

void AtCommandProcessor::processCommand() noexcept {
    if (std::strncmp(command_buffer_, "AT+", 3) != 0) {
        sendError();
        return;
    }

    const char* cmd = command_buffer_ + 3;
    CommandId id = matchCommand(cmd);

    if (id == CommandId::Unknown) {
        sendError();
        return;
    }

    bool query = isQuery(cmd);
    const char* valuePtr = nullptr;
    if (!query) {
        valuePtr = getValuePtr(cmd);
    }

    // Guard: commands that need controller_
    bool needsController = (id == CommandId::Spd || id == CommandId::Cur ||
                            id == CommandId::Mode || id == CommandId::DMode ||
                            id == CommandId::Algo || id == CommandId::Fpid || id == CommandId::Fang ||
                            id == CommandId::Spid || id == CommandId::Cpid ||
                            id == CommandId::PllId || id == CommandId::Acc ||
                            id == CommandId::Status || id == CommandId::Maxvals || id == CommandId::PhaseGains);
    if (needsController && controller_ == nullptr) {
        sendError();
        return;
    }

    switch (id) {
    case CommandId::PhaseGains: {
        const auto result = controller_->phaseGains().estimate();
        if (result.gains[0]) {
            constexpr float unit = PhaseGainEstimator::UNIT;
            char text[40];
            std::snprintf(text, sizeof(text), "%.5f,%.5f,%.5f",
                          result.gains[0] / unit, result.gains[1] / unit, result.gains[2] / unit);
            sendResponse("PHGAIN", text);
        } else sendResponse("PHGAIN", "NA");
        sendOk();
        break;
    }
    case CommandId::Spd: {
        if (query) {
            const auto speed = readInput<&MotorInput::current_speed_rps>(*controller_);
            sendFloatResponse("SPD", numberCast<float>(speed));
        } else {
            float val = parseFloatParam(valuePtr);
            if (val < 0.0f || val > 200.0f) {
                sendError();
                return;
            }
            controller_->setTargetSpeed(val);
            sendOk();
        }
        break;
    }

    case CommandId::Cur: {
        if (query) {
            const auto current = readInput<&MotorInput::target_current>(*controller_);
            sendFloatResponse("CUR", numberCast<float>(current));
        } else {
            float val = parseFloatParam(valuePtr);
            if (val < -6.0f || val > 6.0f) {
                sendError();
                return;
            }
            controller_->setCurrent(val);
            sendOk();
        }
        break;
    }

    case CommandId::Acc: {
        // A single AT+ACC value overrides both slopes of the velocity setpoint.
        if (query) {
            sendFloatResponse("ACC", controller_->getAccelerationRate());
        } else {
            float val = parseFloatParam(valuePtr);
            if (val < 0.0f || val > 1000.0f) {
                sendError();
                return;
            }
            controller_->setAccelerationRate(val);
            sendOk();
        }
        break;
    }

    case CommandId::Mode: {
        if (query) {
            sendIntResponse("MODE", static_cast<int>(readInput<&MotorInput::control_mode>(*controller_)));
        } else {
            int val = parseIntParam(valuePtr);
            if (val < 0 || val > 2 || !controller_->setControlMode(static_cast<ControlMode>(val))) {
                sendError();
                return;
            }
            sendOk();
        }
        break;
    }

    case CommandId::Algo: {
        if (query) {
            sendIntResponse("ALGO", static_cast<int>(controller_->getAlgorithm()));
        } else {
            int val = parseIntParam(valuePtr);
            if (val < 0 || val > 1 || !controller_->setAlgorithm(static_cast<DriveAlgorithm>(val))) {
                sendError();
                return;
            }
            sendOk();
        }
        break;
    }

    case CommandId::Fpid: {
        // FOC d/q current regulator, in volts per amp - not interchangeable
        // with CPID, which outputs duty. See tuneFocCurrentPi().
        if (query) {
            float kp, ki;
            controller_->getFocCurrentPi(kp, ki);
            char buf[64];
            int len = std::snprintf(buf, sizeof(buf), "+FPID:%.4f,%.4f\r\n", kp, ki);
            if (len > 0) write(buf, static_cast<std::size_t>(len));
            sendOk();
        } else {
            float kp, ki;
            if (!parsePiGains(valuePtr, kp, ki)) { sendError(); return; }
            if (!controller_->setFocCurrentPi(kp, ki)) { sendError(); return; }
            sendOk();
        }
        break;
    }

    case CommandId::Fang: {
        // Electrical angle offset between the PLL step angle and the rotor d
        // axis, in electrical degrees. Expect to trim this on the bench; see
        // foc_algorithm.hpp for where the -60 default comes from.
        if (query) {
            sendFloatResponse("FANG", controller_->getFocAngleOffsetDeg());
        } else {
            float val = parseFloatParam(valuePtr);
            if (val < -360.0f || val > 360.0f) {
                sendError();
                return;
            }
            if (!controller_->setFocAngleOffsetDeg(val)) { sendError(); return; }
            sendOk();
        }
        break;
    }

    case CommandId::DMode: {
        if (query) {
            sendIntResponse("DMODE", static_cast<int>(controller_->getDriveMode()));
        } else {
            int val = parseIntParam(valuePtr);
            if (val < 0 || val > static_cast<int>(BldcController::LAST_DRIVE_MODE)) {
                sendError();
                return;
            }
            controller_->setDriveMode(static_cast<DriveMode>(val));
            sendOk();
        }
        break;
    }

    case CommandId::Spid: {
        if (query) {
            float kp, ki;
            controller_->getSpeedPiGains(kp, ki);
            char buf[64];
            int len = std::snprintf(buf, sizeof(buf), "+SPID:%.3f,%.3f\r\n", kp, ki);
            if (len > 0) write(buf, static_cast<std::size_t>(len));
            sendOk();
        } else {
            float kp, ki;
            if (!parsePiGains(valuePtr, kp, ki)) { sendError(); return; }
            if (!controller_->setSpeedPi(kp, ki)) { sendError(); return; }
            sendOk();
        }
        break;
    }

    case CommandId::Cpid: {
#if LIBECU_ENABLE_SIX_STEP
        if (query) {
            float kp, ki;
            controller_->getCurrentPiGains(kp, ki);
            char buf[64];
            int len = std::snprintf(buf, sizeof(buf), "+CPID:%.3f,%.3f\r\n", kp, ki);
            if (len > 0) write(buf, static_cast<std::size_t>(len));
            sendOk();
        } else {
            float kp, ki;
            if (!parsePiGains(valuePtr, kp, ki)) { sendError(); return; }
            if (!controller_->setCurrentPi(kp, ki)) { sendError(); return; }
            sendOk();
        }
#else
        sendError();
#endif
        break;
    }

    case CommandId::PllId: {
        if (query) {
            float kp, ki;
            controller_->getPllBaseGains(kp, ki);
            char buf[64];
            int len = std::snprintf(buf, sizeof(buf), "+PLLID:%.3f,%.3f\r\n",
                kp, ki);
            if (len > 0) write(buf, static_cast<std::size_t>(len));
            sendOk();
        } else {
            float kp, ki;
            if (!parsePiGains(valuePtr, kp, ki)) { sendError(); return; }
            if (!controller_->setPllGains(kp, ki)) { sendError(); return; }
            sendOk();
        }
        break;
    }

    case CommandId::Ver: {
        sendResponse("VER", PI_FIRMWARE_VERSION);
        break;
    }

    case CommandId::Maxvals: {
        const MotorControlParams& params = controller_->getParams();
        char buf[96];
        int len = std::snprintf(buf, sizeof(buf),
            "+MAXVALS:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
            params.max_speed_rps,
            params.min_current,
            params.max_current,
            params.max_voltage,
            params.max_duty_cycle,
            params.max_temperature_c);
        if (len > 0) write(buf, static_cast<std::size_t>(len));
        break;
    }

    case CommandId::Status: {
        using P = ActiveNumericProfile;
        struct {
            ControlMode mode;
            DriveAlgorithm algorithm;
            P::Speed speed;
            P::Current target, id, iq;
            P::Duty duty;
            P::Voltage bus;
            P::Angle angle;
        } s;
        {
            CriticalSection lock;
            const auto& io = controller_->io();
            const auto& e = io.out.electrical;
            s = {io.in.control_mode, io.in.algorithm, io.in.current_speed_rps, io.in.target_current,
                 e.i_d, e.i_q, io.reportedDuty(), e.bus_voltage, e.angle_e_rad};
        }
        // The second wire field is always 1 (current regulation). Keep later fields at their original positions.
        char buf[160];
        int len = std::snprintf(buf, sizeof(buf),
            "+STATUS:%d,1,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%.1f\r\n",
            static_cast<int>(s.mode), numberCast<float>(s.speed), numberCast<float>(s.target),
            numberCast<float>(s.duty), numberCast<float>(s.bus), static_cast<int>(s.algorithm),
            numberCast<float>(s.id), numberCast<float>(s.iq), numberCast<float>(s.angle) * (180.0f / FOC_PI));
        if (len > 0) write(buf, static_cast<std::size_t>(len));
        break;
    }

    case CommandId::Tm: {
        int val = parseIntParam(valuePtr);
        setTelemetryEnabled(val == 1);
        sendOk();
        break;
    }

    case CommandId::Osc: {
        if (query) {
            sendIntResponse("OSC", osc_streaming_ ? 1 : 0);
        } else {
            int val = parseIntParam(valuePtr);
            if (val == 1) {
                startOscilloscope();
            } else {
                stopOscilloscope();
            }
            sendOk();
        }
        break;
    }

    case CommandId::Pll: {
        if (query) {
            sendIntResponse("PLL", pll_telemetry_enabled_ ? 1 : 0);
        } else {
            int val = parseIntParam(valuePtr);
            setPllTelemetryEnabled(val == 1);
            sendOk();
        }
        break;
    }

    case CommandId::HStatus: {
        if (query) {
            sendIntResponse("HSTATUS", hall_telemetry_enabled_ ? 1 : 0);
        } else {
            int val = parseIntParam(valuePtr);
            setHallTelemetryEnabled(val == 1);
            sendOk();
        }
        break;
    }

    case CommandId::HClear: {
        if (controller_) {
            controller_->clearHallFault();
            sendOk();
        } else {
            sendError();
        }
        break;
    }

    default:
        sendError();
        break;
    }
}

void AtCommandProcessor::sendTelemetry() noexcept {
    using P = ActiveNumericProfile;
    struct {
        uint8_t hall, step;
        P::Speed target_speed, speed;
        P::Duty duty;
        P::Current target_current, current;
        P::Voltage bus;
        P::Angle angle;
        P::Temperature temperature;
    } s;
    {
        CriticalSection lock;
        const auto& io = controller_->io();
        const auto& e = io.out.electrical;
        s = {io.out.measured_position, e.target_position, io.in.target_speed_rps, io.in.current_speed_rps,
             io.reportedDuty(), io.in.target_current, io.out.telemetryCurrent(), e.bus_voltage,
             io.out.pll.angle_steps, io.in.temperature_c};
    }

    char buf[128];
    // Temperature is appended, not woven in, so a host that only knows the
    // original nine fields still parses the line.
    int len = std::snprintf(buf, sizeof(buf), "+TM:%u;%u;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.1f;%.1f\n",
            unsigned(s.hall), unsigned(s.step), numberCast<float>(s.target_speed), numberCast<float>(s.speed),
            numberCast<float>(s.duty), numberCast<float>(s.target_current), numberCast<float>(s.current),
            numberCast<float>(s.bus), numberCast<float>(s.angle), numberCast<float>(s.temperature));

    if (len > 0 && static_cast<std::size_t>(len) < sizeof(buf)) {
        write(buf, static_cast<std::size_t>(len));
    }
}

void AtCommandProcessor::sendPllTelemetry(const MotorPLL::PllInfo& info) noexcept {
    if (!pll_telemetry_enabled_) {
        return;
    }

    char buf[64];
    int len = std::snprintf(buf, sizeof(buf), "+PLL:%.3f;%.3f;%.3f;%u;%d\n",
            info.angle_per_second,
            info.pll_integral,
            info.angle,
            static_cast<unsigned>(info.hall_state_raw),
            static_cast<int>(info.is_sync));

    if (len > 0 && static_cast<std::size_t>(len) < sizeof(buf)) {
        write(buf, static_cast<std::size_t>(len));
    }
}

void AtCommandProcessor::sendHallTelemetry(const HallMonitor::Info& info) noexcept {
    if (!hall_telemetry_enabled_) {
        return;
    }

    char buf[96];
    int len = std::snprintf(buf, sizeof(buf), "+HSTATUS:%d;%.2f;%.2f;%.2f;%lu;%lu;%u;%lu\n",
            static_cast<int>(info.fault),
            info.invalid_score,
            info.erratic_score,
            info.edge_accum,
            static_cast<unsigned long>(info.invalid_events),
            static_cast<unsigned long>(info.edges),
            static_cast<unsigned>(info.last_position),
            static_cast<unsigned long>(info.invalid_time_us));

    if (len > 0 && static_cast<std::size_t>(len) < sizeof(buf)) {
        write(buf, static_cast<std::size_t>(len));
    }
}

void AtCommandProcessor::setHallTelemetryEnabled(bool enabled) noexcept {
    hall_telemetry_enabled_ = enabled;
}

bool AtCommandProcessor::isHallTelemetryEnabled() const noexcept {
    return hall_telemetry_enabled_;
}

void AtCommandProcessor::setPllTelemetryEnabled(bool enabled) noexcept {
    pll_telemetry_enabled_ = enabled;
}

bool AtCommandProcessor::isPllTelemetryEnabled() const noexcept {
    return pll_telemetry_enabled_;
}

void AtCommandProcessor::setTelemetryEnabled(bool enabled) noexcept {
    telemetry_enabled_ = enabled;
}

bool AtCommandProcessor::isTelemetryEnabled() const noexcept {
    return telemetry_enabled_;
}

void AtCommandProcessor::startOscilloscope() noexcept {
    CriticalSection cs;
    osc_streaming_ = true;
    osc_phase_ = OscPhase::Accumulating;
    osc_write_index_ = 0;
    osc_read_index_ = 0;
    osc_sample_counter_ = 0;
}

void AtCommandProcessor::stopOscilloscope() noexcept {
    CriticalSection cs;
    osc_streaming_ = false;
    osc_phase_ = OscPhase::Accumulating;
}

namespace {

/// Amperes to the int16 milliamp field, saturating rather than wrapping
template<class Current>
int16_t oscMilliamps(Current amps) noexcept {
    if constexpr (std::is_same<Current, float>::value) {
        const float ma = numericClamp(amps * 1000.0f, -32768.0f, 32767.0f);
        return static_cast<int16_t>(ma);
    } else {
        const int64_t ma = int64_t(amps.raw()) * 1000 / int64_t(Current::SCALE);
        return static_cast<int16_t>(numericClamp<int64_t>(ma, -32768, 32767));
    }
}

template<class Angle>
uint16_t oscAngle(Angle angle) noexcept {
    if constexpr (std::is_same<Angle, float>::value) {
        float rev = angle * (1.0f / FOC_TWO_PI);
        rev -= static_cast<float>(static_cast<int32_t>(rev));
        if (rev < 0.0f) rev += 1.0f;
        return static_cast<uint16_t>(rev * 65536.0f);
    } else {
        constexpr Angle period = number_v<Angle, 628318530718LL, 100000000000LL>;
        const auto wrapped = wrapValue(angle, period);
        // The reciprocal estimate is at most one count low. Correct it with
        // a multiply/compare instead of a software 64-bit divide per OSC sample.
        constexpr uint64_t reciprocal = (uint64_t(1) << 48) / uint32_t(period.raw());
        const uint64_t numerator = uint64_t(wrapped.raw()) << 16;
        uint32_t turn = static_cast<uint32_t>((uint64_t(wrapped.raw()) * reciprocal) >> 32);
        if (uint64_t(turn + 1u) * uint32_t(period.raw()) <= numerator) ++turn;
        return static_cast<uint16_t>(turn);
    }
}

} // namespace

void AtCommandProcessor::captureCurrentSample(const MotorIo& io) noexcept {
    if (!wantsCurrentSample())
        return;

    if (osc_write_index_ >= OSC_BUFFER_SIZE)
        return;

    OscSample& sample = osc_buffer_[osc_write_index_];
    const auto& e = io.out.electrical;
    sample.duty_cycle = static_cast<uint8_t>(dutyToCompare(io.reportedDuty(), 100));
    sample.target_current_ma = oscMilliamps(io.in.target_current);
    sample.measured_current_ma = oscMilliamps(e.measured_current);
    sample.i_d_ma = oscMilliamps(e.i_d);
    sample.i_q_ma = oscMilliamps(e.i_q);

    // Electrical angle folded to one revolution and scaled to 16 bits, so the
    // consumer divides by 65536 to get revolutions without ever seeing a wrap
    // discontinuity that is not real.
    sample.angle_e = oscAngle(e.angle_e_rad);

    sample.position = io.out.measured_position;

    osc_write_index_++;

    if (osc_write_index_ >= OSC_BUFFER_SIZE) {
        osc_phase_ = OscPhase::Outputting;
    }
}

void AtCommandProcessor::processOscOutput() noexcept {
    if (!osc_streaming_)
        return;

    if (osc_phase_ != OscPhase::Outputting)
        return;

    const OscSample& sample = osc_buffer_[osc_read_index_];

    // The first five fields are unchanged from before FOC existed, so an older
    // consumer that splits on commas and takes what it knows still works; the
    // three FOC fields are appended. Angle is in electrical degrees.
    const int angle_deg_e = uint32_t(sample.angle_e) * 360u / 65536u;

    char out_buf[96];
    int len = std::snprintf(out_buf, sizeof(out_buf), "+OSC:%d,%d,%d,%u,%u,%d,%d,%d\r\n",
        static_cast<int>(osc_sample_counter_),
        static_cast<int>(sample.measured_current_ma),
        static_cast<int>(sample.target_current_ma),
        static_cast<unsigned>(sample.duty_cycle),
        static_cast<unsigned>(sample.position),
        static_cast<int>(sample.i_d_ma),
        static_cast<int>(sample.i_q_ma),
        angle_deg_e);

    if (len > 0) {
        write(out_buf, static_cast<std::size_t>(len));
    }

    osc_read_index_++;
    osc_sample_counter_++;

    if (osc_read_index_ >= OSC_BUFFER_SIZE) {
        write("+OSC:\r\n", 7);

        CriticalSection cs;
        osc_read_index_ = 0;
        osc_write_index_ = 0;
        osc_sample_counter_ = 0;
        osc_phase_ = OscPhase::Accumulating;
    }
}

} // namespace libecu
