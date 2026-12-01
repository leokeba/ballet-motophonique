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

}  // namespace

void describe(Object& o, MoveRequest& request) {
    o.value("degrees", request.degrees).range(-3600, 3600).unit("°").doc("Relative output rotation");
    o.value("maxSpeed", request.maxSpeed).range(0.1, Motor::kMaxRpm).unit("rpm");
    o.value("acceleration", request.acceleration).range(0.1, 6000).unit("rpm/s");
}

void Motors::stopAll() {
    for (int i = 0; i < count; i++) items[i].setSpeed(0);
}

void describe(Object& o, Motor& m) {
    o.writeAccess(Access::User);
    Motor::Settings& s = m.settings;
    o.value("speed", [&m] { return m.speed(); }, [&m](float v) { m.setSpeed(v); })
        .range(-Motor::kMaxRpm, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        .watch()
        .doc("Turns per minute, negative the other way, 0 stops and holds. Not stored: the motor boots "
             "stopped, its driver off. Faster than the limit turns at the limit");
    o.value("rpm", [&m] { return m.rpm(); })
        .unit("rpm")
        .ui("precision", 1)
        .watch()
        .doc("The speed now, as ramped. Approximate: the driver's clock isn't calibrated");
    o.value("state", [&m] { return m.state(); },
            {"stopped", "absent", "settling", "running", "stopping", "holding", "moving", "pingPong", "halted"})
        .watch()
        .doc("stopped: the driver off, as at boot. holding: at speed 0, the driver on at its hold current. absent: "
             "the driver doesn't answer. moving: a move, or on the way to the target. pingPong: moving between its "
             "ends until stopped. halted: the driver was disabled underneath; write a speed again. stopped "
             "with a speed: waiting for the motor to coast down at boot");
    o.value("position", [&m] { return m.position(); })
        .unit("°")
        .watch()
        .doc("Open-loop commanded output position, from boot or the last re-zero; while a speed turns it, the "
             "position where it started. Valid only if positionValid is true");
    o.value("positionValid", [&m] { return m.positionValid(); })
        .watch()
        .doc("False once an interruption (a halt while moving) lost steps: targets and ping-pong wait, and moves "
             "are refused, until a re-zero");
    o.action("move", [&m](const MoveRequest& request) -> tesser::Check {
         if (m.moveDegrees(request.degrees, request.maxSpeed, request.acceleration)) return tesser::Check::ok();
         return tesser::Check::fail(
             tesser::Status::NotAllowed,
             "move refused: requires an idle step/dir motor, valid position, and supported settings");
     })
        .label("Move")
        .writeAccess(Access::User)
        .doc("Move by a relative number of degrees at maxSpeed, with the given acceleration, within the travel "
             "window");
    // The state a master's CC mappings write (docs/DESIGN.md section 5.4):
    // never refused, so a mapping never toasts; the motor converges on it.
    o.value("target", [&m] { return m.targetDegrees(); }, [&m](float v) { m.setTarget(v); })
        .range(-100000, 100000)
        .step(0.1)
        .unit("°")
        .watch()
        .doc("Go to this position, degrees from zero, at the move speed; a new target on the way is chased. "
             "Clamped into mechanics' travel window. Not stored. Needs a known position (positionValid)");
    auto& pingPong = o.object("pingPong").label("Ping-pong").doc(
        "Out span degrees in the positive direction from where it starts, and back, until off");
    pingPong.value("on", [&m] { return m.pingPongOn(); }, [&m](bool v) { m.setPingPong(v); })
        .watch()
        .doc("Starts from where the motor comes to rest; off brakes and holds. Not stored");
    setting(pingPong, "span", m, s.pingPongSpan)
        .range(0.1, 3600)
        .step(1)
        .unit("°")
        .persist()
        .doc("From the start to the far end; a new span applies on the way out. Clamped into the travel window");
    o.action("hold", [&m] {
          m.setSpeed(0);
     })
        .label("Stop")
        .writeAccess(Access::User)
        .doc("To 0: ends a move, a target or ping-pong, ramps down and holds, the driver left on at its hold "
             "current");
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
        .doc("Declare the current held position to be 0°; does not move or home the motor");
    setting(o, "acceleration", m, s.acceleration)
        .range(0, 6000)
        .step(1)
        .unit("rpm/s")
        .persist()
        .doc("Up and down; 0 jumps. Sets the driver's ramp");
    setting(o, "moveSpeed", m, s.moveSpeed)
        .range(0.1, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        .persist()
        .doc("How fast the target and ping-pong move, within limit; a change applies to the next leg");
    setting(o, "limit", m, s.limit)
        .range(0, Motor::kMaxRpm)
        .step(0.1)
        .unit("rpm")
        .persist()
        .doc("The fastest the motor turns, either way, whatever speed is asked");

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
        if (describeMotorDrive) describeMotorDrive(*motor, i);
        // The motor claims its drive at begin(): the drive's raw controls are
        // dead here. Hide the ones the tree replaces — stop (Stop does it
        // through the motor), moveRelative, moveTo and setMoveRates (Move, the
        // target and Ping-pong), zeroCommandedPosition and setCommandedPosition (Re-zero)
        // and the ramp (acceleration sets it, every tick) — leaving enabled
        // and velocity as readouts, disabled by their own claim hints.
        for (const char* name : {"stop", "moveRelative", "moveTo", "setMoveRates", "zeroCommandedPosition",
                                 "setCommandedPosition"}) {
            if (tesser::Node* node = motor->child(name)) static_cast<tesser::ActionNode*>(node)->ui("visibleWhen", "claimed=false");
        }
        if (tesser::Node* ramp = motor->child("ramp")) static_cast<Object*>(ramp)->ui("visibleWhen", "claimed=false");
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
    auto& drivers = api.object("drivers").label("Motor drivers").ui("icon", "motor").ui("group", "Hardware");
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        auto& driver = drivers.object(kNames[i]).label(kLabels[i]);
        describeDrive(driver, i);
        // The motor claims the chip at begin(): its ramp is dead here too.
        driver.object("ramp").ui("visibleWhen", "claimed=false");
    }
    api.mount("motion", motion).label("Control loop").ui("icon", "chart").ui("group", "Hardware");
}

}  // namespace motophonique
