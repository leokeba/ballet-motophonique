#include "motophonique/motor.h"

#include <math.h>

namespace motophonique {

using tessermotion::Guard;
using MoveState = tessermotion::StepDirMotor::MoveState;

namespace {

// A moveRelative() refused at rest (the last pulses of a velocity train
// still draining) is tried again each tick for this long before the program
// gives up.
constexpr uint64_t kRetryUs = 1000000;
// TesserMotion's ceiling on a finite move's acceleration, µsteps/s².
constexpr float kMaxMoveAcceleration = 4000000.0f;

}  // namespace

void Motor::setSpeed(float rpm) {
    Guard g(lock());
    endProgram();
    speed_ = rpm;
    if (state_ == State::Halted) state_ = State::Stopped;
}

void Motor::endProgram() {
    if (program_ != Program::None && segmentStarted_ && stepper_) stepper_->hold();
    program_ = Program::None;
    segmentStarted_ = false;
    segmentCancelled_ = false;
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
    segmentCancelled_ = false;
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

float Motor::positionDegrees() const {
    if (!stepper_) return 0;
    float ratio = settings.ratio > 0 ? settings.ratio : 1;
    return static_cast<float>(static_cast<double>(stepper_->commandedPosition256()) * 360.0 * ratio /
                              (static_cast<double>(tessermotion::StepDirMotor::kPositionUnitsPerFullStep) *
                               static_cast<double>(settings.stepsPerTurn)));
}

float Motor::degreesForMicrosteps(int32_t microsteps) const {
    float ratio = settings.ratio > 0 ? settings.ratio : 1;
    uint16_t resolution = drive_.microsteps();
    if (resolution == 0 || settings.stepsPerTurn == 0) return 0;
    return static_cast<float>(static_cast<double>(microsteps) * 360.0 * ratio /
                              (static_cast<double>(settings.stepsPerTurn) * resolution));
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

Motor::Step Motor::startSegment(uint64_t nowUs) {
    if (!stepper_) return Step::Failed;
    if (!stepper_->commandedPositionValid()) {
        // A target or ping-pong waits for a re-zero; a move was counted from
        // a position that is gone.
        return program_ == Program::Move ? Step::Failed : Step::Wait;
    }
    float rpm = programRpm();
    if (rpm <= 0) return program_ == Program::Move ? Step::Failed : Step::Wait;  // a limit of 0 holds

    float from = positionDegrees();
    int32_t steps = 0;
    if (program_ == Program::Move) {
        if (!microstepsForDegrees(clampTravel(from + moveDegrees_) - from, steps)) return Step::Failed;
    } else if (program_ == Program::Target) {
        if (!microstepsForDegrees(clampTravel(target_) - from, steps)) return Step::Failed;
    } else {
        if (!pingPongOriginSet_) {
            pingPongOrigin_ = from;
            pingPongOriginSet_ = true;
            pingPongOutward_ = true;
        }
        // Each leg goes its own way: an end already reached or passed (a
        // span shortened on the way out, the travel window) turns it round.
        bool found = false;
        for (int leg = 0; leg < 2 && !found; leg++) {
            float end = pingPongOutward_ ? pingPongOrigin_ + settings.pingPongSpan : pingPongOrigin_;
            if (!microstepsForDegrees(clampTravel(end) - from, steps)) return Step::Failed;
            found = pingPongOutward_ ? steps > 0 : steps < 0;
            if (!found) pingPongOutward_ = !pingPongOutward_;
        }
        if (!found) return Step::Reached;  // no room between the ends: held
    }
    if (steps == 0) return Step::Reached;

    float speed = microstepsPerSecond(rpm);
    float speedLimit = stepper_->settings.maxSpeed;
    if (isfinite(speedLimit) && speedLimit > 0 && speed > speedLimit) speed = speedLimit;
    float acceleration = programAcceleration();
    if (!isfinite(speed) || speed <= 0 || !stepper_->moveRelative(steps, speed, acceleration, acceleration)) {
        if (!retrying_) {
            retrying_ = true;
            retryUntilUs_ = nowUs + kRetryUs;
        }
        return nowUs < retryUntilUs_ ? Step::Wait : Step::Failed;
    }
    retrying_ = false;
    segmentStarted_ = true;
    segmentCancelled_ = false;
    segmentEnd_ = from + degreesForMicrosteps(steps);
    segmentDirection_ = steps > 0 ? 1 : -1;
    segmentRpm_ = rpm;
    state_ = program_ == Program::PingPong ? State::PingPong : State::Moving;
    return Step::Started;
}

void Motor::runProgram(uint64_t nowUs) {
    if (!stepper_) {
        endProgram();
        drive_.hold();
        state_ = State::Holding;
        return;
    }
    if (segmentStarted_) {
        MoveState moving = stepper_->moveState();
        if (moving == MoveState::Running || moving == MoveState::Stopping) {
            float limit = fabsf(settings.limit);
            if (program_ == Program::Move) {
                // Lowering the limit below a move's speed ends the move.
                if (!isfinite(limit) || moveMaxRpm_ > limit) {
                    stepper_->hold();
                    program_ = Program::None;
                    segmentStarted_ = false;
                    return;
                }
            } else if (!segmentCancelled_) {
                // Braked, then chased anew: past the limit (at the new one),
                // or a goal the segment would pass (TesserMotion's moves
                // can't be retargeted; DIR changes only at rest anyway).
                bool cancel = !isfinite(limit) || segmentRpm_ > limit;
                float goal = 0;
                bool hasGoal = true;
                if (program_ == Program::Target) {
                    goal = clampTravel(target_);
                } else if (pingPongOutward_) {
                    goal = clampTravel(pingPongOrigin_ + settings.pingPongSpan);
                } else {
                    hasGoal = false;  // the way back ends where it started
                }
                float tolerance = degreesForMicrosteps(1) / 2;
                if (hasGoal && (goal - segmentEnd_) * static_cast<float>(segmentDirection_) < -tolerance) {
                    cancel = true;
                }
                if (cancel) {
                    stepper_->hold();
                    segmentCancelled_ = true;
                }
            }
            state_ = program_ == Program::PingPong ? State::PingPong : State::Moving;
            return;
        }
        segmentStarted_ = false;
        segmentCancelled_ = false;
        if (moving != MoveState::Complete && moving != MoveState::Cancelled) {
            // Failed or interrupted: the position may be unknown.
            program_ = Program::None;
            drive_.hold();
            state_ = drive_.enabled() ? State::Holding : State::Halted;
            return;
        }
        if (program_ == Program::Move) {
            program_ = Program::None;
            state_ = State::Holding;
            return;
        }
        // A target or ping-pong goes on toward its goal at once.
    }
    // From a speed: down to rest first.
    if (drive_.actualVelocity() != 0) {
        if (state_ != State::Stopping) drive_.hold();
        state_ = State::Stopping;
        return;
    }
    switch (startSegment(nowUs)) {
        case Step::Started:
            return;
        case Step::Wait:
        case Step::Reached:
            if (program_ == Program::Move) program_ = Program::None;
            state_ = State::Holding;
            return;
        case Step::Failed:
            program_ = Program::None;
            retrying_ = false;
            drive_.hold();
            state_ = drive_.enabled() ? State::Holding : State::Halted;
            return;
    }
}

float Motor::position() {
    Guard g(lock());
    return positionDegrees();
}

bool Motor::positionValid() {
    Guard g(lock());
    return stepper_ && stepper_->commandedPositionValid();
}

float Motor::speed() {
    Guard g(lock());
    return speed_;
}

Motor::State Motor::state() {
    Guard g(lock());
    return state_;
}

float Motor::rpm() {
    Guard g(lock());
    float perRpm = microstepsPerSecond(1);
    return perRpm != 0 ? drive_.actualVelocity() / perRpm : 0;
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
            if (nowUs < coastUntilUs_) return;  // still coasting
            drive_.enable(true);
            sinceUs_ = nowUs;
            state_ = State::Settling;
            return;
        case State::Settling:
            if (!drive_.enabled()) {
                program_ = Program::None;
                segmentStarted_ = false;
                segmentCancelled_ = false;
                state_ = State::Halted;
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
                program_ = Program::None;
                segmentStarted_ = false;
                segmentCancelled_ = false;
                state_ = State::Halted;
                return;
            }
            if (program_ != Program::None) {
                runProgram(nowUs);
                return;
            }
            if (stepper_) {
                const auto moveState = stepper_->moveState();
                if (moveState == MoveState::Running || moveState == MoveState::Stopping) return;
            }
            if (turn) {
                // Every tick, so the deadman never runs out while turning.
                state_ = State::Running;
                drive_.setVelocity(microstepsPerSecond(to));
                return;
            }
            if (state_ == State::Holding) return;
            state_ = State::Stopping;
            drive_.hold();  // ramps down, then stays enabled at standstill
            if (drive_.actualVelocity() == 0) state_ = State::Holding;
            return;
    }
}

void Motor::stop() {
    program_ = Program::None;
    segmentStarted_ = false;
    segmentCancelled_ = false;
    retrying_ = false;
    drive_.enable(false);
    state_ = State::Halted;
}

}  // namespace motophonique
