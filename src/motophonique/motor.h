#pragma once

// A stepper motor turned at a signed speed (docs/DESIGN.md section 5.1): a
// TesserMotion part driving a MotionDrive at a velocity (a TMC2209's VACTUAL,
// or a step and direction generator's pulses for a TMC5160), in turns per
// minute of what it turns, through the drive's ramp. One number says everything: a speed other than 0 enables
// the driver, waits at standstill, then turns; 0 ramps down to a stop and
// holds there, the driver enabled at its hold current (Leo, 2026-11-12). The
// velocity is renewed every tick, so the driver's deadman never stops a
// turning motor and a master writing the speed needn't renew it. The motor claims its drive, and its chip too: their trees' controls are readouts.
//
// Added to Motion before its driver, so the velocity it sets reaches the
// chip in the same tick. Built on Fluante's spinner (fluante-firmware).

#include <stdint.h>

#include <functional>
#include <string>
#include <utility>

#include "tessermotion/motion.h"
#include "tessermotion/step_dir.h"
#include "tessermotion/tmc2209.h"

namespace motophonique {

// For a drive whose steps are pulses, at most 51,200 a second (TesserMotion's
// StepDirMotor): the finest that turn a 200-step motor at the factory limit,
// 120 rpm. Coarser would reach further, but the 30 or so pulses queued ahead
// of a change are then more degrees: 0.4 here, 3.4 at 16.
constexpr uint16_t kFactoryMicrosteps = 128;

class Motor : public tessermotion::Part {
public:
    enum class State : uint8_t {
        Stopped,   // never asked to turn since boot or a halt: the driver off
        Absent,    // asked to turn, the driver doesn't answer
        Settling,  // enabled, at standstill before turning
        Running,   // turning, ramping to the speed
        Stopping,  // ramping down to 0, then holding
        Holding,   // speed 0: at standstill, the driver enabled (its hold current)
        Moving,    // a finite move: the move action, or on the way to a target
        PingPong,  // moving between two points until stopped
        Halted,    // the driver was disabled underneath (Motion::stopAll(),
                   // a reset of the chip): waits for a speed to be written
    };

    // What moves the motor, or holds it at its end: the last of them written.
    enum class Mode : uint8_t { None, Speed, Target, PingPong, Move };

    // The fastest speed the tree takes, either way, rpm.
    static constexpr float kMaxRpm = 1000;

    struct Settings {
        float acceleration = 60;  // rpm/s, up and down; 0 jumps
        float limit = 120;        // rpm: faster speeds are turned at this
        // How fast the Move action, a target and ping-pong run, rpm, still
        // within limit.
        float moveSpeed = 30;
        // Turns of what the motor turns per motor turn (a pulley's or a
        // gearbox's ratio); 1 for the shaft itself.
        float ratio = 1;
        uint16_t stepsPerTurn = 200;  // the motor's full steps
        // At standstill after enabling, before turning: stealthChop's
        // automatic tuning wants 130 ms at least.
        uint32_t settleMs = 300;
        // At boot, after a driver found coasting (its power stage was off
        // through the ESP32's reset while the motor turned), or after any
        // reset of a step and direction drive, which can't tell a coasting
        // rotor from a still one (Leo, 2026-11-15): the wait before enabling.
        uint32_t coastMs = 10000;
        // Degrees: ping-pong's distance from where it starts out to its far
        // end, in the positive direction.
        float pingPongSpan = 90;
        // Degrees from zero: every target, ping-pong end and move is clamped
        // into this window (safety; the master's mapping sets a lane's
        // range).
        float travelMin = -3600;
        float travelMax = 3600;
    };

    // `owner` names the motor in the drive's claim ("driven by <owner>").
    // `chip`: the TMC2209 behind `drive`, to adopt a chip found turning at
    // boot; null for a step and direction drive, which has no found state.
    Motor(tessermotion::MotionDrive& drive, tessermotion::TmcDriver* chip, const char* owner = "motor",
          tessermotion::StepDirMotor* stepper = nullptr)
        : drive_(drive), chip_(chip), stepper_(stepper), owner_(owner) {}

    // Under lock() once added to Motion (the tree does).
    Settings settings;

    // From any task: these take Motion's lock.
    // The speed asked, rpm, signed: 0 stops and holds. Writing it leaves a
    // halt.
    void setSpeed(float rpm);
    // Starts a relative degree move at the given output speed and
    // acceleration: refused unless idle (the page's Move).
    bool moveDegrees(float degrees, float maxRpm, float accelerationRpmPerSecond);
    // State a master's CC mappings write (docs/DESIGN.md section 5.4): the
    // motor converges on it, so merged or repeated writes do no harm. Never
    // refused; each leaves a speed (ramping down first) and a halt.
    // An absolute position, degrees from zero: moves there at moveSpeed; a
    // new target mid-move retargets the move (TesserMotion's moveTo: on to
    // it, or braking and coming back). Clamped into the travel window; reads
    // back what was asked.
    void setTarget(float degrees);
    float targetDegrees();
    // Ping-pong between where it starts and pingPongSpan beyond, at
    // moveSpeed, until off (or a speed, a target, a hold). A span written
    // on the way out retargets the leg; moveSpeed, acceleration and limit
    // apply to the leg running.
    void setPingPong(bool on);
    bool pingPongOn();
    // Ends a target or ping-pong the way a lost writer does: braking to a
    // hold. Anything else (a speed, a move) is left alone.
    void releaseTarget();
    void releasePingPong();
    bool zeroPosition();
    void onProgramWritten(std::function<void()> callback);
    float position();
    bool positionValid();
    // Nothing turning or moving (a target already reached counts as idle),
    // held or stopped, and the position known: what the Move action needs.
    bool ready();
    float speed();
    State state();
    Mode mode();
    // Everything wrong with the motor, a sentence each: its driver's faults
    // (absent, a short, too hot, no motor supply, an open load, its power
    // lost), its pulses, its position lost; "" when nothing is. Read here so
    // that a page of motors doesn't need the drivers' trees.
    std::string problem();
    float rpm();  // the speed now, as the driver ramps it
    // The fastest the step generator's pulses turn it, rpm of output, at the
    // microsteps and gearing in effect (its settings.maxSpeed); infinity for
    // a drive that makes its own steps.
    float reachableRpm();
    // Why `limit` can't be reached, and the microsteps that would; "" when
    // it can.
    std::string limitNotice();

    // The driver's velocity for `rpm`, in µsteps/s, at the microsteps in
    // effect (also rpm/s to µsteps/s²): the driver keeps the speed through
    // a change. Under the lock.
    float microstepsPerSecond(float rpm) const;
    // Converts an output rotation into signed µsteps at the current
    // resolution, rejecting non-finite and out-of-range commands.
    bool microstepsForDegrees(float degrees, int32_t& microsteps) const;
    // The speed turned at: the speed asked, within ±limit. Under the lock.
    float turnSpeed() const;
    // `degrees` within the travel window. Under the lock.
    float clampTravel(float degrees) const;

    // Halted at once, and kept from turning until block(false): what is asked
    // meanwhile (a master's writes, a part playing) waits, its driver off.
    void block(bool on);

    // Part
    void begin() override;
    void update(uint64_t nowUs) override;
    // Motion::stopAll(): disabled at once, halted; the speed keeps what was
    // asked.
    void stop() override;

private:
    // What the motor converges on, beside a speed. Move: one relative
    // segment from rest, ended as asked. Target and PingPong: the end is
    // recomputed each tick from what was last written, and the running move
    // retargeted when it or its rates change.
    enum class Program : uint8_t { None, Move, PingPong, Target };
    void endProgram();  // brakes a running segment, then holds
    void enterProgram(Program program);
    float degrees(int64_t position256) const;  // under the lock
    float positionDegrees() const;  // where the last train started; under the lock
    // Under the lock, each tick: what the driver's faults need remembered.
    void watchDriver(uint64_t nowUs);
    // The driver was disabled underneath.
    void halted();
    int64_t position256(float degrees) const;
    float programRpm() const;
    float programAcceleration() const;
    // A refused start at rest: true while it may still be retried.
    bool retry(uint64_t nowUs);
    void runMove(uint64_t nowUs);
    void runTarget(uint64_t nowUs);  // Target and PingPong
    // Runs the program from Running/Stopping/Holding/Moving/PingPong.
    void runProgram(uint64_t nowUs);

    tessermotion::MotionDrive& drive_;
    tessermotion::TmcDriver* chip_;
    tessermotion::StepDirMotor* stepper_;
    const char* owner_;
    float speed_ = 0;  // never stored: a motor boots stopped
    State state_ = State::Stopped;
    uint64_t sinceUs_ = 0;  // entered Settling
    bool blocked_ = false;  // block()
    bool booted_ = false;   // the first update, which sees what the chip found
    uint64_t coastUntilUs_ = 0;
    Program program_ = Program::None;
    // Move: the relative degrees, then (once started) the goal.
    float moveDegrees_ = 0;
    float moveMaxRpm_ = 0;
    float moveAccelerationRpmPerSecond_ = 0;
    // Target: what was asked, unclamped; 0 at boot (the boot position).
    float target_ = 0;
    // PingPong: where it started (set at its first segment) and which end
    // it heads for.
    bool pingPongOriginSet_ = false;
    float pingPongOrigin_ = 0;
    bool pingPongOutward_ = true;
    // The move running: its end (Target and PingPong) and its rates, posted
    // to TesserMotion again when one changes.
    bool segmentStarted_ = false;
    int64_t segmentEnd256_ = 0;
    float segmentRpm_ = 0;
    float segmentAcceleration_ = 0;
    // Refused moveRelative() calls at rest, retried until this.
    uint64_t retryUntilUs_ = 0;
    bool retrying_ = false;
    std::function<void()> programWritten_;
    // watchDriver(). The chip's open load flag means something while the
    // motor turns only: believed once steady for a while, then kept.
    bool openLoad_ = false;
    uint64_t openLoadSinceUs_ = 0;  // the flag differs from openLoad_ since
    // Since the driver was last enabled, and why it then halted by itself.
    uint32_t resets_ = 0;
    bool missed_ = false;
    enum class HaltedBy : uint8_t { Asked, Reset, Lost };
    HaltedBy haltedBy_ = HaltedBy::Asked;
};

}  // namespace motophonique
