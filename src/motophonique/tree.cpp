// The /motors and /drivers trees (docs/DESIGN.md section 6).
#include "motophonique/tree.h"

#include "tessermotion/tree_setting.h"
#include "tessermotion/trees.h"

namespace motophonique {

namespace {

using tesser::Access;
using tesser::Object;
using tessermotion::setting;

const char* const kNames[Motors::kMax] = {"1", "2", "3", "4", "5", "6", "7", "8"};
const char* const kLabels[Motors::kMax] = {"Motor 1", "Motor 2", "Motor 3", "Motor 4",
                                           "Motor 5", "Motor 6", "Motor 7", "Motor 8"};
const char* const kDriverLabels[Motors::kMax] = {"Motor 1 driver", "Motor 2 driver", "Motor 3 driver", "Motor 4 driver",
                                                 "Motor 5 driver", "Motor 6 driver", "Motor 7 driver", "Motor 8 driver"};

}  // namespace

void describe(Object& o, MoveRequest& request) {
    o.value("degrees", request.degrees)
        .label("Turn by")
        .range(-3600, 3600)
        .step(15)
        .unit("°")
        .ui("widget", "number")
        .doc("Turn by, in degrees of output rotation; negative the other way");
}

void Motors::block(bool on) {
    for (int i = 0; i < count; i++) items[i].block(on);
}

void Motors::stopAll() {
    for (int i = 0; i < count; i++) items[i].setSpeed(0);
}

void describe(Object& o, Motor& m) {
    o.writeAccess(Access::User);
    Motor::Settings& s = m.settings;
    o.value("state", [&m] { return m.state(); },
            {"stopped", "absent", "settling", "running", "stopping", "holding", "moving", "pingPong", "halted"})
        .ui("labels", "Stopped,No driver,Starting,Turning,Braking,Holding,Moving,Ping-pong,Halted")
        .watch()
        .doc("stopped: the driver off, as at boot. holding: at speed 0, the driver on at its hold current. absent: "
             "the driver doesn't answer. moving: a move, or on the way to the target. pingPong: moving between its "
             "ends until stopped. halted: the driver was disabled underneath; write a speed again. stopped "
             "with a speed: waiting for the motor to coast down at boot");
    o.value("mode", [&m] { return m.mode(); }, {"none", "speed", "target", "pingPong", "move"})
        .label("Controlled by")
        .ui("labels", "Nothing,Speed,Go to,Ping-pong,Move")
        .watch()
        .doc("What the motor follows: the last written of its speed, its target, ping-pong and Move. Writing "
             "another ends it, and so does Stop");
    o.value("problem", [&m] { return m.problem(); })
        .label("Problem")
        .watch()
        .ui("style", "warning")
        .ui("visibleWhen", "problem!=")
        .doc("Everything wrong with the motor: its driver absent, without motor supply, shorted, too hot, shut down, "
             "reset, or with an open load; its position lost. Empty when nothing is");
    o.value("limitNotice", [&m] { return m.limitNotice(); })
        .label("Limit not reached")
        .watch()
        .ui("style", "warning")
        .ui("visibleWhen", "limitNotice!=")
        .doc("The step pulses have a highest rate (the driver's Step and direction, maxSpeed): each halving of "
             "the microsteps doubles the speed it gives. Empty when the limit is within it");
    o.value("rpm", [&m] { return m.rpm(); })
        .label("Speed now")
        .unit("rpm")
        .ui("precision", 1)
        .watch()
        .doc("The speed now, as ramped. Approximate: the driver's clock isn't calibrated");
    o.value("position", [&m] { return m.position(); })
        .unit("°")
        .ui("precision", 1)
        .watch()
        .doc("Open-loop commanded output position, from boot or the last re-zero, as it turns: ahead of "
             "the shaft by the pulses queued. Valid only if positionValid is true");
    o.value("speed", [&m] { return m.speed(); }, [&m](float v) { m.setSpeed(v); })
        .range(-Motor::kMaxRpm, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        // The slider spans ±limit, not ±kMaxRpm (TesserUI's ui.bounds:
        // nothing before the pin that reads it, DESIGN section 9).
        .ui("bounds", "limit")
        .watch()
        .doc("Turns per minute, negative the other way, 0 stops and holds. Not stored: the motor boots "
             "stopped, its driver off. Faster than the limit turns at the limit");
    // The state a master's CC mappings write (docs/DESIGN.md section 5.4):
    // never refused, so a mapping never toasts; the motor converges on it.
    o.value("target", [&m] { return m.targetDegrees(); }, [&m](float v) { m.setTarget(v); })
        .label("Go to")
        .range(-100000, 100000)
        .step(0.1)
        .unit("°")
        // Not a slider: a pixel of its range would be more than a turn.
        .ui("widget", "number")
        .watch()
        .doc("Go to this position, degrees from zero, at the move speed; a new target on the way retargets the "
             "move. Clamped into mechanics' travel window. Not stored. Needs a known position (positionValid)");
    o.action("move", [&m](const MoveRequest& request) -> tesser::Check {
         if (m.moveDegrees(request.degrees, m.settings.moveSpeed, m.settings.acceleration)) return tesser::Check::ok();
         return tesser::Check::fail(
             tesser::Status::NotAllowed,
             "move refused: requires an idle step/dir motor, valid position, and supported settings");
     })
        .label("Move")
        .writeAccess(Access::User)
        .ui("enabledWhen", "ready=true")
        .doc("Turn by the degrees, at Move speed and acceleration, within the travel window");
    // One speed and one ramp for every move, target and ping-pong: the same
    // numbers the manual speed obeys.
    setting(o, "moveSpeed", m, s.moveSpeed)
        .range(0.1, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        .ui("bounds", "limit")
        .persist()
        .doc("How fast Move, the target and ping-pong turn, still within limit; a change reaches the move running");
    // Set once, not played by hand: in the page's folded "Advanced". They
    // stay here, not in an object, because a master reads and maps them by
    // these paths (docs/DESIGN.md section 5.4).
    setting(o, "acceleration", m, s.acceleration)
        .range(0, 6000)
        .step(1)
        .unit("rpm/s")
        .ui("widget", "number")
        .ui("advanced")
        .persist()
        .doc("Up and down; 0 jumps. Sets the driver's ramp, and each move's");
    setting(o, "limit", m, s.limit)
        .range(0, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        .ui("widget", "number")
        .ui("advanced")
        .persist()
        .doc("The fastest the motor turns, either way, whatever speed is asked");
    o.value("positionValid", [&m] { return m.positionValid(); })
        .ui("advanced")
        .watch()
        .doc("False once an interruption (a halt while moving) lost steps: targets and ping-pong wait, and moves "
             "are refused, until a re-zero");
    o.value("ready", [&m] { return m.ready(); })
        .ui("widget", "led")
        .ui("advanced")
        .watch()
        .doc("Stopped or holding with a known position: what Move waits for, its button greyed while the motor "
             "turns, ramps or moves");

    auto& pingPong = o.object("pingPong").label("Ping-pong").doc(
        "Out by the amplitude in the positive direction from where it starts, and back, until off");
    pingPong.value("on", [&m] { return m.pingPongOn(); }, [&m](bool v) { m.setPingPong(v); })
        .watch()
        .doc("Starts from where the motor comes to rest; off brakes and holds. Not stored");
    setting(pingPong, "span", m, s.pingPongSpan)
        .label("Amplitude")
        .range(0.1, 3600)
        .step(15)
        .unit("°")
        .ui("widget", "number")
        .persist()
        .doc("Out from the start this far, and back; a new one retargets the leg out. Clamped into the travel "
             "window");
    o.action("hold", [&m] {
          m.setSpeed(0);
     })
        .label("Stop")
        .ui("style", "danger")
        .writeAccess(Access::User)
        .doc("To 0: ends a move, a target or ping-pong, ramps down and holds, the driver left on at its hold "
             "current. Always available: at rest it changes nothing");
    o.action("disable", [&m, &o] {
         m.stop();
         o.changed();
     })
        .label("Disable all")
        // The board's drivers share one enable line (docs/DESIGN.md section 3).
        .ui("confirm", "Disable every motor? They share one enable line: all stop at once and no longer hold, so "
                       "a load on them can move.")
        .writeAccess(Access::User)
        .doc("Every motor's driver off at once (they share one enable line), no hold current: the motors turn freely "
             "by hand, and are halted. A speed written turns a motor again");
    o.action("zeroPosition", [&m, &o] {
         if (!m.zeroPosition()) {
             return tesser::Check::fail(
                 tesser::Status::NotAllowed,
                 "re-zero refused: requires an idle step/dir motor held at zero speed");
         }
         o.changed();
         return tesser::Check::ok();
     })
        .label("Re-zero position")
        .writeAccess(Access::Admin)
        .ui("enabledWhen", "state=holding")
        .doc("Declare the current held position to be 0°; does not move or home the motor");

    auto& mech = o.object("mechanics")
                     .label("Mechanics")
                     .persist()
                     .writeAccess(Access::Admin)
                     .ui("collapsed");
    setting(mech, "ratio", m, s.ratio)
        .range(0.001, 1000)
        .step(0.001)
        .doc("Turns of what the motor turns per motor turn (pulleys, a gearbox): speeds are counted there. 1 for "
             "the shaft");
    setting(mech, "stepsPerTurn", m, s.stepsPerTurn).range(1, 1000).doc("The motor's full steps per turn");
    setting(mech, "travelMin", m, s.travelMin)
        .range(-100000, 100000)
        .step(1)
        .unit("°")
        .doc("The lowest position, degrees from zero, that a target, ping-pong or move goes to: further is "
             "clamped here");
    setting(mech, "travelMax", m, s.travelMax)
        .range(-100000, 100000)
        .step(1)
        .unit("°")
        .doc("The highest position, degrees from zero, that a target, ping-pong or move goes to");

    auto& start = o.object("start")
                      .label("Start")
                      .persist()
                      .writeAccess(Access::Admin)
                      .doc("What starting does before turning")
                      .ui("collapsed");
    setting(start, "settle", m, s.settleMs).range(0, 10000).unit("ms").doc("At standstill after enabling");
    setting(start, "coast", m, s.coastMs)
        .range(0, 60000)
        .unit("ms")
        .doc("At boot, when the driver was found coasting (off through a reset of the ESP32 alone): the wait for "
             "the motor to stop before enabling it");
}

void describe(Object& o, Motors& motors) {
    o.writeAccess(Access::User);
    o.action("stop", [&motors, &o] {
         motors.stopAll();
         o.changed();
     })
        .label("Stop all")
        .doc("Every speed to 0: each motor ramps down and holds")
        .ui("style", "danger")
        .ui("icon", "power");
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        describe(o.object(kNames[i]).label(kLabels[i]), motors.items[i]);
    }
}

void mountTree(tesser::Api& api, Motors& motors, tessermotion::Motion& motion, const DriveTree& describeDrive,
               const MotorDriveTree& describeMotorDrive) {
    auto& tree = api.mount("motors", motors).label("Motors").ui("icon", "motor");
    // A speed's writer is remembered (TesserAPI's trackWriter()): when that
    // device is lost (api.writerLost(), from TesserKIT's peers.onDeviceLost())
    // the motor stops on its ramp. A speed written without a device (this
    // controller's page, its serial API) has no writer to lose.
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        auto* motor = static_cast<Object*>(tree.child(kNames[i]));
        if (!motor) continue;
        tesser::Node* speed = motor->child("speed");
        if (!speed) continue;
        Motor& m = motors.items[i];
        m.onProgramWritten([&api, speed, motor] {
            api.wrote(*speed);
            motor->changed();
        });
        api.trackWriter(*speed, [&m](tesser::Node& node, tesser::PeerLoss) {
            m.setSpeed(0);
            node.changed();
        });
        // A lost master's target and ping-pong brake and hold too.
        if (tesser::Node* target = motor->child("target")) {
            api.trackWriter(*target, [&m, motor](tesser::Node&, tesser::PeerLoss) {
                m.releaseTarget();
                motor->changed();
            });
        }
        if (auto* pingPong = static_cast<Object*>(motor->child("pingPong"))) {
            if (tesser::Node* on = pingPong->child("on")) {
                api.trackWriter(*on, [&m](tesser::Node& node, tesser::PeerLoss) {
                    m.releasePingPong();
                    node.changed();
                });
            }
        }
    }
    // An index: a driver's tree is big (its registers), so a page shows, and
    // follows, one at a time.
    auto& drivers = api.object("drivers").label("Motor drivers").ui("icon", "motor").ui("group", "Hardware").ui("page");
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        auto& driver = drivers.object(kNames[i]).label(kDriverLabels[i]);
        describeDrive(driver, i);
        // The motor claims the chip at begin(): its ramp is dead here too.
        driver.object("ramp").ui("visibleWhen", "claimed=false");
        // The step and direction generator that turns this chip, with the
        // motor's readings of it (position, move state, pulses): a drive's
        // internals live under its drive, not on the motor's page (§6, §7).
        // Its raw controls stay, disabled by the motor's claim.
        if (describeMotorDrive) {
            auto& generator = driver.object("step").label("Step and direction").ui("collapsed");
            describeMotorDrive(generator, i);
        }
    }
    api.mount("motion", motion).label("Control loop").ui("icon", "chart").ui("group", "Hardware");
}

}  // namespace motophonique
