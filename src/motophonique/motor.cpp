#include "motophonique/motor.h"

#include <math.h>
#include <stdio.h>

namespace motophonique {

using tessermotion::Guard;
using MoveState = tessermotion::StepDirMotor::MoveState;

namespace {

// A move TesserMotion refuses at rest is tried again each tick for this long
// before the program gives up.
constexpr uint64_t kRetryUs = 1000000;
// The open load flag is believed once steady for this long while turning.
constexpr uint64_t kOpenLoadUs = 500000;
// TesserMotion's ceiling on a finite move's acceleration, µsteps/s².
constexpr float kMaxMoveAcceleration = 4000000.0f;

}  // namespace

void Motor::setSpeed(float rpm) {
    Guard g(lock());
    if (rpm != 0 && program_ != Program::None) {
        // The velocity takes over the running move from its speed, with no
        // stop on the way (TesserMotion e4bdab8): update() sets it.
        program_ = Program::None;
        segmentStarted_ = false;
        retrying_ = false;
    } else {
        endProgram();  // 0: the move brakes, then holds
    }
    speed_ = rpm;
    if (state_ == State::Halted) state_ = State::Stopped;
}

void Motor::endProgram() {
    if (program_ != Program::None && segmentStarted_ && stepper_) stepper_->hold();
    program_ = Program::None;
    segmentStarted_ = false;
    retrying_ = false;
}

void Motor::enterProgram(Program program) {
    // From a speed, the motor ramps down first: runProgram() waits for rest.
    speed_ = 0;
    program_ = program;
    retrying_ = false;
    if (state_ == State::Halted) state_ = State::Stopped;
    if (programWritten_) programWritten_();
}

bool Motor::moveDegrees(float degrees, float maxRpm, float accelerationRpmPerSecond) {
    Guard g(lock());
    bool idle = program_ == Program::None || (program_ == Program::Target && !segmentStarted_);
    if (!stepper_ || !idle || speed_ != 0 || !isfinite(degrees) || !isfinite(maxRpm) ||
        !isfinite(accelerationRpmPerSecond) || maxRpm <= 0 || accelerationRpmPerSecond <= 0 ||
        !stepper_->commandedPositionValid()) {
        return false;
    }
    float limit = fabsf(settings.limit);
    if (!isfinite(limit) || limit <= 0) return false;
    int32_t steps = 0;
    if (!microstepsForDegrees(degrees, steps)) return false;
    float acceleration = microstepsPerSecond(accelerationRpmPerSecond);
    if (!isfinite(acceleration) || acceleration > kMaxMoveAcceleration) return false;
    moveDegrees_ = degrees;
    moveMaxRpm_ = maxRpm > limit ? limit : maxRpm;
    moveAccelerationRpmPerSecond_ = accelerationRpmPerSecond;
    enterProgram(Program::Move);
    return true;
}

void Motor::setTarget(float degrees) {
    Guard g(lock());
    if (!isfinite(degrees)) return;
    target_ = degrees;
    if (program_ != Program::Target) enterProgram(Program::Target);
}

float Motor::targetDegrees() {
    Guard g(lock());
    return target_;
}

void Motor::setPingPong(bool on) {
    Guard g(lock());
    if (on) {
        if (program_ == Program::PingPong) return;
        // It starts out from wherever the motor comes to rest.
        pingPongOriginSet_ = false;
        pingPongOutward_ = true;
        enterProgram(Program::PingPong);
    } else if (program_ == Program::PingPong) {
        endProgram();
    }
}

bool Motor::pingPongOn() {
    Guard g(lock());
    return program_ == Program::PingPong;
}

void Motor::releaseTarget() {
    Guard g(lock());
    if (program_ == Program::Target) endProgram();
}

void Motor::releasePingPong() {
    Guard g(lock());
    if (program_ == Program::PingPong) endProgram();
}

bool Motor::zeroPosition() {
    Guard g(lock());
    bool idle = program_ == Program::None || (program_ == Program::Target && !segmentStarted_);
    if (!stepper_ || !idle || speed_ != 0 || state_ != State::Holding || !drive_.enabled()) return false;
    if (!stepper_->zeroCommandedPosition()) return false;
    // A target counted from the old zero would move the motor: the target
    // becomes where it is.
    program_ = Program::None;
    target_ = 0;
    return true;
}

void Motor::onProgramWritten(std::function<void()> callback) {
    Guard g(lock());
    programWritten_ = std::move(callback);
}

float Motor::positionDegrees() const { return stepper_ ? degrees(stepper_->commandedPosition256()) : 0; }

float Motor::degrees(int64_t position256) const {
    float ratio = settings.ratio > 0 ? settings.ratio : 1;
    return static_cast<float>(static_cast<double>(position256) * 360.0 * ratio /
                              (static_cast<double>(tessermotion::StepDirMotor::kPositionUnitsPerFullStep) *
                               static_cast<double>(settings.stepsPerTurn)));
}

int64_t Motor::position256(float degrees) const {
    float ratio = settings.ratio > 0 ? settings.ratio : 1;
    return llround(static_cast<double>(degrees) * static_cast<double>(settings.stepsPerTurn) *
                   static_cast<double>(tessermotion::StepDirMotor::kPositionUnitsPerFullStep) /
                   (360.0 * static_cast<double>(ratio)));
}

float Motor::clampTravel(float degrees) const {
    float lo = settings.travelMin, hi = settings.travelMax;
    if (lo > hi) {
        float t = lo;
        lo = hi;
        hi = t;
    }
    return degrees < lo ? lo : degrees > hi ? hi : degrees;
}

float Motor::programRpm() const {
    float limit = fabsf(settings.limit);
    if (!isfinite(limit)) return 0;
    float rpm = program_ == Program::Move ? moveMaxRpm_ : settings.moveSpeed;
    if (!isfinite(rpm) || rpm <= 0) return 0;
    return rpm > limit ? limit : rpm;
}

float Motor::programAcceleration() const {
    float rpmPerSecond = program_ == Program::Move ? moveAccelerationRpmPerSecond_ : settings.acceleration;
    float acceleration = fabsf(microstepsPerSecond(rpmPerSecond));
    // 0 jumps, as for a speed: as fast as a finite move may.
    if (!isfinite(acceleration) || acceleration <= 0 || acceleration > kMaxMoveAcceleration) {
        return kMaxMoveAcceleration;
    }
    return acceleration;
}

bool Motor::retry(uint64_t nowUs) {
    if (!retrying_) {
        retrying_ = true;
        retryUntilUs_ = nowUs + kRetryUs;
    }
    return nowUs < retryUntilUs_;
}

// The page's Move: one relative segment from rest, refused unless idle when
// asked (moveDegrees()), so TesserMotion's adding to a running move isn't
// used.
void Motor::runMove(uint64_t nowUs) {
    MoveState moving = stepper_->moveState();
    if (segmentStarted_) {
        if (moving == MoveState::Running || moving == MoveState::Stopping) {
            // Lowering the limit below a move's speed ends the move.
            float limit = fabsf(settings.limit);
            if (!isfinite(limit) || moveMaxRpm_ > limit) {
                stepper_->hold();
                program_ = Program::None;
                segmentStarted_ = false;
                return;
            }
            state_ = State::Moving;
            return;
        }
        segmentStarted_ = false;
        program_ = Program::None;
        if (moving == MoveState::Complete || moving == MoveState::Cancelled) {
            state_ = State::Holding;
        } else {  // failed or interrupted: the position may be unknown
            drive_.hold();
            state_ = drive_.enabled() ? State::Holding : State::Halted;
        }
        return;
    }
    // From a speed still ramping down: rest first.
    if (drive_.actualVelocity() != 0) {
        if (state_ != State::Stopping) drive_.hold();
        state_ = State::Stopping;
        return;
    }
    float rpm = programRpm();
    float from = positionDegrees();
    int32_t steps = 0;
    bool ok = stepper_->commandedPositionValid() && rpm > 0 &&
              microstepsForDegrees(clampTravel(from + moveDegrees_) - from, steps);
    if (ok && steps == 0) {  // clamped to where it is
        program_ = Program::None;
        state_ = State::Holding;
        return;
    }
    float speed = microstepsPerSecond(rpm);
    float speedLimit = stepper_->settings.maxSpeed;
    if (isfinite(speedLimit) && speedLimit > 0 && speed > speedLimit) speed = speedLimit;
    float acceleration = programAcceleration();
    if (ok && stepper_->moveRelative(steps, speed, acceleration, acceleration)) {
        retrying_ = false;
        segmentStarted_ = true;
        state_ = State::Moving;
        return;
    }
    if (ok && retry(nowUs)) {
        state_ = State::Holding;
        return;
    }
    program_ = Program::None;
    retrying_ = false;
    drive_.hold();
    state_ = drive_.enabled() ? State::Holding : State::Halted;
}

// Target and ping-pong: TesserMotion's moveTo() toward the end now, posted
// again whenever the end or the rates change (a retarget: on to the new end,
// or braking and coming back).
void Motor::runTarget(uint64_t nowUs) {
    MoveState moving = stepper_->moveState();
    bool active = segmentStarted_ && (moving == MoveState::Running || moving == MoveState::Stopping);
    if (segmentStarted_ && !active) {
        segmentStarted_ = false;
        if (moving != MoveState::Complete && moving != MoveState::Cancelled) {
            // Failed or interrupted: the position may be unknown.
            program_ = Program::None;
            retrying_ = false;
            drive_.hold();
            state_ = drive_.enabled() ? State::Holding : State::Halted;
            return;
        }
        // A leg reached: the other end next.
        if (program_ == Program::PingPong && moving == MoveState::Complete) pingPongOutward_ = !pingPongOutward_;
    }
    State resting = drive_.actualVelocity() != 0 ? State::Stopping : State::Holding;
    if (!active) {
        // A speed braking out is taken over by the move (TesserMotion
        // 57d5034); hold() sets its velocity to 0 first.
        if (resting == State::Stopping && state_ != State::Stopping) drive_.hold();
        if (!stepper_->commandedPositionValid()) {  // waits for a re-zero
            state_ = resting;
            return;
        }
    }
    float rpm = programRpm();
    if (rpm <= 0) {  // a limit of 0: held where the move brakes to
        if (active) stepper_->hold();
        state_ = resting;
        return;
    }

    float from = positionDegrees();  // exact at rest; a running move's start otherwise
    if (program_ == Program::PingPong && !pingPongOriginSet_ && !active) {
        pingPongOrigin_ = from;
        pingPongOriginSet_ = true;
        pingPongOutward_ = true;
    }
    float end = 0;
    if (program_ == Program::Target) {
        end = clampTravel(target_);
    } else {
        end = clampTravel(pingPongOutward_ ? pingPongOrigin_ + settings.pingPongSpan : pingPongOrigin_);
    }
    if (!active) {
        int32_t steps = 0;
        if (!microstepsForDegrees(end - from, steps)) {
            endProgram();
            state_ = resting;
            return;
        }
        if (program_ == Program::PingPong && (pingPongOutward_ ? steps <= 0 : steps >= 0)) {
            // That end is already reached or passed (a span shortened, the
            // travel window): the other one.
            pingPongOutward_ = !pingPongOutward_;
            end = clampTravel(pingPongOutward_ ? pingPongOrigin_ + settings.pingPongSpan : pingPongOrigin_);
            if (!microstepsForDegrees(end - from, steps) || (pingPongOutward_ ? steps <= 0 : steps >= 0)) {
                state_ = resting;  // no room between the ends: held
                return;
            }
        }
        if (steps == 0) {  // there
            state_ = resting;
            return;
        }
    }

    int64_t end256 = position256(end);
    float acceleration = programAcceleration();
    State going = program_ == Program::PingPong ? State::PingPong : State::Moving;
    if (active && end256 == segmentEnd256_ && rpm == segmentRpm_ && acceleration == segmentAcceleration_) {
        state_ = going;
        return;
    }
    float speed = microstepsPerSecond(rpm);
    float speedLimit = stepper_->settings.maxSpeed;
    if (isfinite(speedLimit) && speedLimit > 0 && speed > speedLimit) speed = speedLimit;
    if (stepper_->moveTo(end256, speed, acceleration, acceleration)) {
        retrying_ = false;
        segmentStarted_ = true;
        segmentEnd256_ = end256;
        segmentRpm_ = rpm;
        segmentAcceleration_ = acceleration;
        state_ = going;
        return;
    }
    if (active) {  // the running move goes on; posted again next tick
        state_ = going;
        return;
    }
    if (retry(nowUs)) {
        state_ = resting;
        return;
    }
    endProgram();
    drive_.hold();
    state_ = drive_.enabled() ? State::Holding : State::Halted;
}

void Motor::runProgram(uint64_t nowUs) {
    if (!stepper_) {
        endProgram();
        drive_.hold();
        state_ = State::Holding;
        return;
    }
    if (program_ == Program::Move) {
        runMove(nowUs);
    } else {
        runTarget(nowUs);
    }
}

float Motor::position() {
    Guard g(lock());
    return stepper_ ? degrees(stepper_->livePosition256()) : 0;
}

bool Motor::positionValid() {
    Guard g(lock());
    return stepper_ && stepper_->commandedPositionValid();
}

bool Motor::ready() {
    Guard g(lock());
    bool idle = program_ == Program::None || (program_ == Program::Target && !segmentStarted_);
    return stepper_ && idle && speed_ == 0 && (state_ == State::Stopped || state_ == State::Holding) &&
           stepper_->commandedPositionValid();
}

float Motor::speed() {
    Guard g(lock());
    return speed_;
}

Motor::State Motor::state() {
    Guard g(lock());
    return state_;
}

Motor::Mode Motor::mode() {
    Guard g(lock());
    switch (program_) {
        case Program::Move:
            return Mode::Move;
        case Program::PingPong:
            return Mode::PingPong;
        case Program::Target:
            return Mode::Target;
        case Program::None:
            break;
    }
    return speed_ != 0 && state_ != State::Halted ? Mode::Speed : Mode::None;
}

std::string Motor::problem() {
    using tessermotion::TmcError;
    Guard g(lock());
    std::string all;
    auto say = [&all](const char* text) {
        if (!all.empty()) all += ". ";
        all += text;
    };
    tessermotion::TmcDriver::Status s;
    if (chip_) s = chip_->status();
    if (!drive_.present()) {
        say(s.lastError == TmcError::WrongVersion ? "The driver's answers are garbled, or it is another chip: check its wiring"
                                                  : "The driver doesn't answer: check its power and wiring");
    } else if (chip_) {
        if (s.undervoltage) say("The driver has no motor supply, or too low: check the motor power");
        if (s.shortToGround) say("Short circuit to ground: check the motor's wires, then Disable all to clear it");
        if (s.shortToSupply) say("Short circuit to the supply or between coils: check the motor's wires, then Disable all to clear it");
        if (s.overtemperature) {
            say("The driver is too hot and shut its output down");
        } else if (s.overtemperatureWarning) {
            say("The driver is getting too hot: lower its currents or cool it");
        }
        // The chip's summary of a short or the heat; alone, it is what
        // stopped it before.
        if (s.driverError && !s.shortToGround && !s.shortToSupply && !s.overtemperature) {
            say("The driver shut its output down after a short circuit or overheating");
        }
        if (openLoad_) say("Open load: a motor coil may be disconnected (can be a false alarm at high speed)");
    }
    if (state_ == State::Halted && haltedBy_ == HaltedBy::Reset) say("The driver lost its power and stopped the motor");
    if (state_ == State::Halted && haltedBy_ == HaltedBy::Lost) say("The driver stopped answering for a while and stopped the motor");
    if (stepper_ && !stepper_->pulseOutputReady()) say("The step pulses didn't start: restart the controller");
    if (stepper_ && !stepper_->commandedPositionValid()) {
        say("Position lost, the motor was interrupted: Go to and Ping-pong wait until Re-zero, on the motor's page");
    }
    return all;
}

void Motor::watchDriver(uint64_t nowUs) {
    if (!chip_) return;
    tessermotion::TmcDriver::Status s = chip_->status();
    if (!s.present) missed_ = true;
    bool turning = s.present && drive_.enabled() && !s.standstill && drive_.actualVelocity() != 0;
    if (!turning || s.openLoad == openLoad_) {
        openLoadSinceUs_ = nowUs;
    } else if (nowUs - openLoadSinceUs_ >= kOpenLoadUs) {
        openLoad_ = s.openLoad;
    }
}

void Motor::halted() {
    program_ = Program::None;
    segmentStarted_ = false;
    state_ = State::Halted;
    haltedBy_ = !chip_ ? HaltedBy::Asked
                : chip_->status().resets != resets_ ? HaltedBy::Reset
                : missed_ ? HaltedBy::Lost
                          : HaltedBy::Asked;
}

float Motor::rpm() {
    Guard g(lock());
    float perRpm = microstepsPerSecond(1);
    return perRpm != 0 ? drive_.actualVelocity() / perRpm : 0;
}

float Motor::reachableRpm() {
    Guard g(lock());
    float perRpm = fabsf(microstepsPerSecond(1));
    float most = stepper_ ? stepper_->settings.maxSpeed : 0;
    return perRpm > 0 && isfinite(most) && most > 0 ? most / perRpm : INFINITY;
}

std::string Motor::limitNotice() {
    Guard g(lock());
    float limit = fabsf(settings.limit);
    float reach = reachableRpm();
    // A part in a thousand is rounding.
    if (!isfinite(limit) || limit <= reach * 1.001f) return std::string();
    // The finest microsteps that reach it.
    int now = drive_.microsteps();
    int fit = now;
    while (fit > 0 && limit > reach * static_cast<float>(now) / static_cast<float>(fit) * 1.001f) fit /= 2;
    char text[160];
    int n = snprintf(text, sizeof(text), "%.4g rpm at most, not %.4g, with %d microsteps", static_cast<double>(reach),
                     static_cast<double>(limit), now);
    size_t at = n > 0 ? static_cast<size_t>(n) : 0;
    if (fit > 0) {
        snprintf(text + at, sizeof(text) - at, ": stop the motor and set %d in Motor drivers", fit);
    } else {
        snprintf(text + at, sizeof(text) - at, ", nor with fewer: lower the limit");
    }
    return text;
}

float Motor::microstepsPerSecond(float rpm) const {
    float ratio = settings.ratio > 0 ? settings.ratio : 1;
    float motorTurnsPerSecond = rpm / 60.0f / ratio;
    return motorTurnsPerSecond * static_cast<float>(settings.stepsPerTurn) *
           static_cast<float>(drive_.microsteps());
}

bool Motor::microstepsForDegrees(float degrees, int32_t& microsteps) const {
    Guard g(lock());
    if (!isfinite(degrees) || !isfinite(settings.ratio) || settings.ratio <= 0 ||
        settings.stepsPerTurn == 0) {
        return false;
    }
    uint16_t resolution = drive_.microsteps();
    if (resolution == 0) return false;
    float requested = degrees * static_cast<float>(settings.stepsPerTurn) * static_cast<float>(resolution) /
                      (360.0f * settings.ratio);
    if (!isfinite(requested)) return false;
    requested = roundf(requested);
    constexpr float kMinSteps = static_cast<float>(INT32_MIN);
    constexpr float kMaxStepsExclusive = -kMinSteps;
    if (requested < kMinSteps || requested >= kMaxStepsExclusive) return false;
    microsteps = static_cast<int32_t>(requested);
    return true;
}

float Motor::turnSpeed() const {
    float limit = fabsf(settings.limit);
    return speed_ > limit ? limit : speed_ < -limit ? -limit : speed_;
}

void Motor::begin() {
    drive_.claim(owner_);
    if (chip_) chip_->claim(owner_);
}

void Motor::update(uint64_t nowUs) {
    // The driver's ramp follows the motor's acceleration, in its units.
    drive_.ramp.acceleration = fabsf(microstepsPerSecond(settings.acceleration));
    watchDriver(nowUs);
    float to = turnSpeed();
    bool turn = to != 0 || program_ != Program::None;
    if (!booted_) {
        booted_ = true;
        if (chip_) {
            tessermotion::TmcFound found = chip_->status().found;
            if (found == tessermotion::TmcFound::Turning && drive_.enabled()) {
                // Adopted at the speed it turned at: down to a stop on the
                // ramp, then held (a motor boots at speed 0), unless a speed
                // was written first.
                state_ = turn ? State::Running : State::Stopping;
            } else if (found == tessermotion::TmcFound::Coasting) {
                coastUntilUs_ = nowUs + static_cast<uint64_t>(settings.coastMs) * 1000;
            }
        } else {
            // A step and direction drive can't tell a coasting rotor from a
            // still one: wait before enabling it, as for a coasting chip.
            coastUntilUs_ = nowUs + static_cast<uint64_t>(settings.coastMs) * 1000;
        }
    }
    switch (state_) {
        case State::Halted:
            return;
        case State::Stopped:
        case State::Absent:
            if (!turn) {
                state_ = State::Stopped;
                return;
            }
            if (!drive_.present()) {
                state_ = State::Absent;
                return;
            }
            if (blocked_ || nowUs < coastUntilUs_) return;  // blocked, or still coasting
            drive_.enable(true);
            haltedBy_ = HaltedBy::Asked;
            missed_ = false;
            if (chip_) resets_ = chip_->status().resets;
            sinceUs_ = nowUs;
            state_ = State::Settling;
            return;
        case State::Settling:
            if (!drive_.enabled()) {
                halted();
                return;
            }
            if (!turn) {
                state_ = State::Holding;  // enabled: 0 holds
                return;
            }
            if (nowUs - sinceUs_ >= static_cast<uint64_t>(settings.settleMs) * 1000) {
                if (program_ != Program::None) {
                    runProgram(nowUs);
                    return;
                }
                state_ = State::Running;
                drive_.setVelocity(microstepsPerSecond(to));
            }
            return;
        case State::Moving:
        case State::PingPong:
        case State::Running:
        case State::Stopping:
        case State::Holding:
            if (!drive_.enabled()) {
                halted();
                return;
            }
            if (program_ != Program::None) {
                runProgram(nowUs);
                return;
            }
            if (turn) {
                // Every tick, so the deadman never runs out while turning. A
                // move still playing (a target or ping-pong a speed ended) is
                // taken over from its speed (TesserMotion e4bdab8).
                state_ = State::Running;
                drive_.setVelocity(microstepsPerSecond(to));
                return;
            }
            if (stepper_) {
                // A move braking to its end (a hold, a lowered limit): held
                // once it has.
                const auto moveState = stepper_->moveState();
                if (moveState == MoveState::Running || moveState == MoveState::Stopping) return;
            }
            if (state_ == State::Holding) return;
            state_ = State::Stopping;
            drive_.hold();  // ramps down, then stays enabled at standstill
            if (drive_.actualVelocity() == 0) state_ = State::Holding;
            return;
    }
}

void Motor::block(bool on) {
    Guard g(lock());
    if (on && !blocked_) stop();
    blocked_ = on;
}

void Motor::stop() {
    program_ = Program::None;
    segmentStarted_ = false;
    retrying_ = false;
    drive_.enable(false);
    state_ = State::Halted;
    haltedBy_ = HaltedBy::Asked;
}

}  // namespace motophonique
