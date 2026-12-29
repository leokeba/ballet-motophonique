// The state a master's CC mappings write (docs/DESIGN.md section 5.4): an
// absolute target chased through new values, braking when a move would pass
// it; ping-pong as a gate with a live span; the travel window; a speed
// handing over to a target; a lost master's target and ping-pong holding;
// the access and persistence of the new nodes. On the fake TMC5160 and
// pulse output, with TesserMotion's velocity counting (4dde0a6).
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "rig.h"

namespace {

using ChoreoState = motophonique::Motor::State;

struct ChoreoRig {
    fake::Gpio gpio;
    fake::Spi bus;
    fake::Tmc5160 chip;
    tessermotion::Tmc5160 driver{bus, tessermotion::Tmc5160Config{5, -1}, &gpio};
    fake::PulseOutput output;
    tessermotion::StepDirGroup group{22, &gpio};
    tessermotion::StepDirMotor stepper{output, driver, group, tessermotion::StepDirConfig{12, 13}, &gpio};
    motophonique::Motor motor{stepper, &driver, "motor", &stepper};
    motophonique::Motors motors{&motor, 1};
    tessermotion::Motion motion;
    tesser::Api api;
    uint64_t now = 1000000;

    ChoreoRig() {
        chip.stepDir = true;
        chip.attach(bus, 5);
        driver.settings.microsteps = 256;
        CHECK(group.add(stepper));
        motion.add(group);
        motion.add(driver);
        motion.add(motor);
        motion.add(stepper);
        motophonique::mountTree(api, motors, motion,
                                [this](tesser::Object& o, int) { tessermotion::describe(o, driver); },
                                [this](tesser::Object& o, int) { tessermotion::describe(o, stepper); });
        motor.settings.coastMs = 0;
        motor.settings.settleMs = 0;
        fake::now = now;
        motion.begin();
    }

    void tick(int count = 1) {
        for (int i = 0; i < count; ++i) {
            now += 20000;
            fake::now = now;
            motion.step(now);
        }
    }
    // Plays every pulse asked and ticks, until the motor rests (a target
    // reached, a hold) or `ticks` run out.
    void settle(int ticks = 40) {
        for (int i = 0; i < ticks; ++i) {
            output.pump(1000000);
            tick();
            if (motor.state() == ChoreoState::Holding && !output.running()) return;
        }
    }
    // Plays the move running (a ping-pong's leg, braking and coming back
    // when retargeted) to its end, then ticks once: the next leg starts.
    // TesserMotion's getters settle a drained train themselves, so the end
    // is seen before the tick that moves on.
    void finishLeg() {
        using Move = tessermotion::StepDirMotor::MoveState;
        for (int i = 0; i < 40; ++i) {
            for (int j = 0; j < 10 && !output.running(); ++j) tick();
            output.pump(1000000);
            Move m = stepper.moveState();
            if (m == Move::Complete || m == Move::Cancelled) break;
            tick();
        }
        tick();
    }

    tesser::Status set(const char* path, const char* body, tesser::Access access = tesser::Access::User,
                       const tesser::PeerAddress* device = nullptr) {
        JsonDocument doc;
        deserializeJson(doc, body);
        tesser::Request request;
        request.op = tesser::Op::Set;
        request.path = path;
        request.body = doc.as<JsonVariantConst>();
        request.client.authenticated = true;
        request.client.access = access;
        if (device) {
            for (uint8_t i = 0; i < device->length && i < sizeof(request.client.device); i++) {
                request.client.device[i] = device->bytes[i];
            }
            request.client.deviceLength = device->length;
        }
        tesser::StringReply reply;
        api.handle(request, reply);
        return reply.status;
    }
    std::string get(const char* path) {
        tesser::Request request;
        request.op = tesser::Op::Get;
        request.path = path;
        tesser::StringReply reply;
        api.handle(request, reply);
        return reply.body;
    }
};

tesser::PeerAddress masterDevice() {
    const uint8_t b[6] = {0x48, 0x9d, 0x31, 0xc5, 0xce, 0x01};
    return tesser::PeerAddress::fromBytes(b, sizeof(b));
}

}  // namespace

TEST(target_moves_to_absolute_positions) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/target", "90") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.motor.state() == ChoreoState::Moving);
    CHECK(r.output.running());
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(near(r.motor.position(), 90, 0.01));
    CHECK_EQ(r.get("/motors/1/target"), "90");

    CHECK(r.set("/motors/1/target", "-45") == tesser::Status::Ok);
    r.tick();
    CHECK(r.motor.state() == ChoreoState::Moving);
    r.settle();
    CHECK(near(r.motor.position(), -45, 0.01));
    CHECK(r.motor.positionValid());
    CHECK(r.driver.enabled());  // held there
}

TEST(target_at_boot_holds_where_it_is) {
    ChoreoRig r;
    // The value it already reads: written, it still takes the motor.
    CHECK(r.set("/motors/1/target", "0") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.driver.enabled());
    CHECK(!r.output.running());
}

TEST(target_further_on_is_chased_after_the_move) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/target", "90") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(3000) > 0);
    // A sweep: newer targets the same way, while the first move plays.
    CHECK(r.set("/motors/1/target", "120") == tesser::Status::Ok);
    CHECK(r.set("/motors/1/target", "180") == tesser::Status::Ok);
    r.tick();
    CHECK(r.motor.state() == ChoreoState::Moving);
    CHECK_EQ(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Running, true);  // not braked
    r.settle();
    CHECK(near(r.motor.position(), 180, 0.01));
}

TEST(target_behind_the_move_brakes_and_comes_back) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/target", "360") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(5000) > 0);  // about 35° out
    CHECK(r.set("/motors/1/target", "10") == tesser::Status::Ok);
    r.tick();
    // Retargeted (TesserMotion's moveTo): one move, braking past 10 and
    // coming back, never ending at 360.
    CHECK(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Running);
    CHECK(r.motor.state() == ChoreoState::Moving);
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(near(r.motor.position(), 10, 0.01));
    CHECK(r.motor.positionValid());
}

TEST(target_is_clamped_into_the_travel_window) {
    ChoreoRig r;
    r.motor.settings.travelMin = -30;
    r.motor.settings.travelMax = 45;
    CHECK(r.set("/motors/1/target", "90") == tesser::Status::Ok);  // not refused: no toast on the master
    r.tick(3);
    r.settle();
    CHECK(near(r.motor.position(), 45, 0.01));
    CHECK_EQ(r.get("/motors/1/target"), "90");  // what was asked
    CHECK(r.set("/motors/1/target", "-1000") == tesser::Status::Ok);
    r.tick();
    r.settle();
    CHECK(near(r.motor.position(), -30, 0.01));
}

TEST(target_after_a_speed_ramps_down_then_moves) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/speed", "30") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.motor.state() == ChoreoState::Running);
    size_t pulses = 0;
    for (int i = 0; i < 10; i++) {
        pulses += r.output.pump(400);
        r.tick();
    }
    CHECK(pulses > 0);
    CHECK(r.set("/motors/1/target", "0") == tesser::Status::Ok);
    CHECK_EQ(r.get("/motors/1/speed"), "0");  // the target took over
    r.tick();
    CHECK(r.motor.state() == ChoreoState::Stopping);
    r.settle(80);
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.motor.positionValid());  // counted through the speed (TesserMotion 4dde0a6)
    CHECK(near(r.motor.position(), 0, 0.01));
}

TEST(target_waits_for_a_position_lost_to_a_halt) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/target", "360") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(2000) > 0);
    r.motion.stopAll();  // mid-move: pulses lost
    r.tick();
    CHECK(r.motor.state() == ChoreoState::Halted);
    CHECK(!r.motor.positionValid());
    // A target written now waits, held, for a re-zero, never refused.
    CHECK(r.set("/motors/1/target", "90") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(!r.output.running());
    // The re-zero ends the target: the motor doesn't jump to one counted
    // from the old zero.
    CHECK(r.set("/motors/1/zeroPosition", "null", tesser::Access::Admin) == tesser::Status::Ok);
    r.tick(3);
    CHECK(!r.output.running());
    CHECK_EQ(r.get("/motors/1/target"), "0");
    CHECK(r.set("/motors/1/target", "30") == tesser::Status::Ok);
    r.tick();
    r.settle();
    CHECK(near(r.motor.position(), 30, 0.01));
}

TEST(ping_pong_runs_from_its_gate_and_stops_on_it) {
    ChoreoRig r;
    r.motor.settings.pingPongSpan = 90;
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.motor.state() == ChoreoState::PingPong);
    CHECK_EQ(r.get("/motors/1/pingPong/on"), "true");
    r.finishLeg();
    CHECK(near(r.motor.position(), 90, 0.01));  // out
    r.finishLeg();
    CHECK(near(r.motor.position(), 0, 0.01));  // back
    r.finishLeg();
    CHECK(near(r.motor.position(), 90, 0.01));
    r.tick(2);
    CHECK(r.output.pump(2000) > 0);  // on the way back
    CHECK(r.set("/motors/1/pingPong/on", "false") == tesser::Status::Ok);
    CHECK_EQ(r.get("/motors/1/pingPong/on"), "false");
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.motor.position() < 90);
    CHECK(r.motor.position() > 0);
    CHECK(r.motor.positionValid());
}

TEST(ping_pong_span_applies_on_the_way_out) {
    ChoreoRig r;
    r.motor.settings.pingPongSpan = 90;
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(5000) > 0);  // about 35° out of 90
    // Shorter than where it is: the leg out is retargeted, braking past the
    // new end and coming back to it, then the leg back.
    CHECK(r.set("/motors/1/pingPong/span", "20") == tesser::Status::Ok);
    r.tick();
    CHECK(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Running);
    r.finishLeg();
    CHECK(near(r.motor.position(), 20, 0.01));  // the new span
    r.finishLeg();
    CHECK(near(r.motor.position(), 0, 0.01));
    r.finishLeg();
    CHECK(near(r.motor.position(), 20, 0.01));
    // Longer, on the way back: the next leg out goes further.
    r.tick(2);
    CHECK(r.output.pump(1000) > 0);
    CHECK(r.set("/motors/1/pingPong/span", "60") == tesser::Status::Ok);
    r.finishLeg();
    CHECK(near(r.motor.position(), 0, 0.01));
    r.finishLeg();
    CHECK(near(r.motor.position(), 60, 0.01));
    CHECK(r.motor.state() == ChoreoState::PingPong);
}

TEST(ping_pong_ends_are_clamped_into_the_travel_window) {
    ChoreoRig r;
    r.motor.settings.travelMax = 30;
    r.motor.settings.pingPongSpan = 90;
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    r.finishLeg();
    CHECK(near(r.motor.position(), 30, 0.01));
    r.finishLeg();
    CHECK(near(r.motor.position(), 0, 0.01));
}

TEST(ping_pong_goes_on_slower_under_a_lowered_limit) {
    ChoreoRig r;
    r.motor.settings.moveSpeed = 30;
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(10) > 0);
    r.motor.settings.limit = 10;
    r.tick();
    // The leg running slows down to the limit (its rates posted again).
    CHECK(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Running);
    r.finishLeg();
    CHECK(near(r.motor.position(), 90, 0.01));
    r.output.periods.clear();
    r.finishLeg();  // out again, at the limit
    CHECK(r.motor.state() == ChoreoState::PingPong);
    CHECK(!r.output.periods.empty());
    uint32_t shortest = UINT32_MAX;
    for (uint32_t period : r.output.periods) shortest = period < shortest ? period : shortest;
    CHECK(shortest >= 1172u);  // 10 rpm at 256 microsteps
}

TEST(speed_and_hold_end_a_target_or_ping_pong) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(2000) > 0);
    CHECK(r.set("/motors/1/hold", "null") == tesser::Status::Ok);
    CHECK_EQ(r.get("/motors/1/pingPong/on"), "false");
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);

    CHECK(r.set("/motors/1/target", "180") == tesser::Status::Ok);
    r.tick();
    CHECK(r.output.pump(2000) > 0);
    CHECK(r.set("/motors/1/speed", "0") == tesser::Status::Ok);
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.motor.position() < 180);
    r.tick(5);
    CHECK(!r.output.running());  // the target doesn't come back
}

TEST(a_lost_master_holds_its_target_and_ping_pong) {
    ChoreoRig r;
    tesser::PeerAddress master = masterDevice();
    CHECK(r.set("/motors/1/target", "360", tesser::Access::User, &master) == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(2000) > 0);
    r.api.writerLost(master, tesser::PeerLoss::Silent);
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.motor.position() < 360);

    CHECK(r.set("/motors/1/pingPong/on", "true", tesser::Access::User, &master) == tesser::Status::Ok);
    r.tick(3);
    CHECK(r.output.pump(2000) > 0);
    r.api.writerLost(master, tesser::PeerLoss::Restarted);
    CHECK_EQ(r.get("/motors/1/pingPong/on"), "false");
    r.settle();
    CHECK(r.motor.state() == ChoreoState::Holding);

    // The page's own ping-pong has no writer to lose.
    CHECK(r.set("/motors/1/pingPong/on", "true") == tesser::Status::Ok);
    r.tick(3);
    r.api.writerLost(master, tesser::PeerLoss::Silent);
    r.tick();
    CHECK(r.motor.state() == ChoreoState::PingPong);
}

TEST(choreography_nodes_access_and_persistence) {
    std::string stored;
    {
        ChoreoRig r;
        CHECK(r.set("/motors/1/target", "10", tesser::Access::User) == tesser::Status::Ok);
        CHECK(r.set("/motors/1/pingPong", R"({"span":45})", tesser::Access::User) == tesser::Status::Ok);
        CHECK(r.set("/motors/1/moveSpeed", "20", tesser::Access::User) == tesser::Status::Ok);
        CHECK(r.set("/motors/1/mechanics/travelMax", "720", tesser::Access::User) == tesser::Status::Unauthorized);
        CHECK(r.set("/motors/1/mechanics/travelMax", "720", tesser::Access::Admin) == tesser::Status::Ok);
        CHECK(r.set("/motors/1/target", "1e6") == tesser::Status::InvalidValue);  // beyond the node's range
        stored = r.api.persistedState();
        CHECK(stored.find("\"target\"") == std::string::npos);
        CHECK(stored.find("\"on\"") == std::string::npos);
    }
    ChoreoRig r;
    CHECK(r.api.restore(stored) == tesser::Status::Ok);
    CHECK_EQ(r.motor.settings.pingPongSpan, 45.0f);
    CHECK_EQ(r.motor.settings.moveSpeed, 20.0f);
    CHECK_EQ(r.motor.settings.travelMax, 720.0f);
    CHECK_EQ(r.motor.targetDegrees(), 0.0f);
    CHECK(!r.motor.pingPongOn());
}

TEST(target_move_speed_applies_to_the_running_move) {
    ChoreoRig r;
    r.motor.settings.moveSpeed = 30;
    CHECK(r.set("/motors/1/target", "720") == tesser::Status::Ok);
    r.tick(3);
    for (int i = 0; i < 10; i++) {
        r.output.pump(2000);
        r.tick();
    }
    CHECK(r.set("/motors/1/moveSpeed", "10") == tesser::Status::Ok);
    r.tick();
    CHECK(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Running);  // not ended
    r.output.periods.clear();
    r.output.pump(30000);  // past the queued block and the slowdown
    r.output.periods.erase(r.output.periods.begin(), r.output.periods.end() - 100);
    for (uint32_t period : r.output.periods) CHECK(period >= 1172u);  // 10 rpm at 256 microsteps
    r.settle(200);
    CHECK(near(r.motor.position(), 720, 0.01));
}

TEST(the_stepper_tree_cant_move_a_claimed_motor) {
    ChoreoRig r;
    r.tick(2);
    // TesserMotion's own actions, under /drivers/1/step, claimed by the motor:
    // a master can't move it or rewrite its position around the motor.
    CHECK(r.set("/drivers/1/step/moveTo", R"({"position256":51200,"maxSpeed":1000,"acceleration":1000,"deceleration":1000})") !=
          tesser::Status::Ok);
    CHECK(r.set("/drivers/1/step/setCommandedPosition", R"({"position256":5000})", tesser::Access::Admin) !=
          tesser::Status::Ok);
    CHECK(r.set("/drivers/1/step/setMoveRates", R"({"maxSpeed":100000})", tesser::Access::Admin) != tesser::Status::Ok);
    r.tick(3);
    CHECK(!r.output.running());
    CHECK(near(r.motor.position(), 0, 0.001));
}

TEST(an_acceleration_lane_reaches_a_turning_speed) {
    ChoreoRig r;
    r.motor.settings.acceleration = 1;  // rpm/s: 60 rpm would take a minute
    CHECK(r.set("/motors/1/speed", "60") == tesser::Status::Ok);
    for (int i = 0; i < 50; i++) {
        r.output.pump(50);  // the fake plays pulses without time: few, so the ramp stays short
        r.tick();
    }
    float slow = r.motor.rpm();
    CHECK(slow > 0);
    CHECK(slow < 5);
    // Raised while the train plays: it ramps at the new rate (TesserMotion
    // 874ac20; a train kept its first acceleration before).
    CHECK(r.set("/motors/1/acceleration", "6000") == tesser::Status::Ok);
    for (int i = 0; i < 25; i++) {
        r.output.pump(20000);
        r.tick();
    }
    CHECK(near(r.motor.rpm(), 60, 1));
}

TEST(a_speed_takes_over_a_target_without_stopping) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/target", "720") == tesser::Status::Ok);
    r.tick(3);
    for (int i = 0; i < 10; i++) {
        r.output.pump(2000);
        r.tick();
    }
    CHECK(r.motor.state() == ChoreoState::Moving);
    float cruising = r.motor.rpm();
    CHECK(cruising > 20);
    // A speed lane takes over from the move's speed: no braking to rest
    // (TesserMotion e4bdab8).
    CHECK(r.set("/motors/1/speed", "60") == tesser::Status::Ok);
    r.tick();
    CHECK(r.motor.state() == ChoreoState::Running);
    CHECK(r.stepper.moveState() == tessermotion::StepDirMotor::MoveState::Cancelled);
    CHECK(r.output.running());  // the same train plays on
    float lowest = r.motor.rpm();
    for (int i = 0; i < 25; i++) {
        r.output.pump(1000);
        r.tick();
        if (r.motor.rpm() < lowest) lowest = r.motor.rpm();
    }
    CHECK(lowest >= cruising - 1);  // it never slowed down on the way
    CHECK(near(r.motor.rpm(), 60, 1));
    // Back to 0: it ramps down and holds, the position counted throughout.
    CHECK(r.set("/motors/1/speed", "0") == tesser::Status::Ok);
    r.settle(200);
    CHECK(r.motor.state() == ChoreoState::Holding);
    CHECK(r.motor.positionValid());
    CHECK(r.motor.position() > 0);
}

// The step pulses' highest rate (docs/DESIGN.md section 5.1): the factory
// microsteps reach the factory limit; finer ones don't, and the motor says so.
TEST(the_factory_microsteps_reach_the_factory_limit) {
    ChoreoRig r;
    r.driver.settings.microsteps = motophonique::kFactoryMicrosteps;
    r.tick();
    CHECK(near(r.motor.reachableRpm(), 120, 0.01));
    CHECK_EQ(r.motor.limitNotice(), std::string());
    CHECK(r.set("/motors/1/speed", "120") == tesser::Status::Ok);
    float fastest = 0;
    for (int i = 0; i < 400; ++i) {
        r.output.pump(20000);
        r.tick();
        fastest = std::max(fastest, r.motor.rpm());
    }
    CHECK(near(fastest, 120, 0.5));
}

TEST(a_limit_the_pulses_cant_reach_is_said) {
    ChoreoRig r;  // 256 microsteps
    r.tick();
    CHECK(near(r.motor.reachableRpm(), 60, 0.01));
    CHECK_EQ(r.get("/motors/1/limitNotice"),
             "\"60 rpm at most, not 120, with 256 microsteps: stop the motor and set 128 in Motor drivers\"");

    // As fast as the limit asks, no more: 1000 rpm needs 8.
    CHECK(r.set("/motors/1/limit", "1000") == tesser::Status::Ok);
    CHECK(r.motor.limitNotice().find("set 8 in") != std::string::npos);
    CHECK(r.set("/motors/1/limit", "60") == tesser::Status::Ok);
    CHECK_EQ(r.motor.limitNotice(), std::string());

    // Gearing 100:1: 0.6 rpm out at 256, 153.6 at full steps.
    r.motor.settings.ratio = 0.01f;
    r.tick();
    CHECK(r.motor.limitNotice().find("set 2 in") != std::string::npos);
    CHECK(r.set("/motors/1/limit", "200") == tesser::Status::Ok);
    CHECK(r.motor.limitNotice().find("lower the limit") != std::string::npos);
}

TEST(a_drive_that_makes_its_own_steps_has_no_highest_rate) {
    Rig r;
    CHECK(std::isinf(r.motor[0].reachableRpm()));
    CHECK_EQ(r.motor[0].limitNotice(), std::string());
}

// What the page shows of a motor (docs/DESIGN.md section 7): which of the
// speed, the target, ping-pong and Move it follows, and what is wrong.
TEST(the_mode_is_the_last_thing_written) {
    ChoreoRig r;
    using tesser::Status;
    CHECK_EQ(r.get("/motors/1/mode"), "\"none\"");
    CHECK(r.set("/motors/1/speed", "30") == Status::Ok);
    r.tick(5);
    CHECK_EQ(r.get("/motors/1/mode"), "\"speed\"");
    CHECK(r.set("/motors/1/pingPong/on", "true") == Status::Ok);
    CHECK_EQ(r.get("/motors/1/mode"), "\"pingPong\"");
    CHECK(r.set("/motors/1/target", "10") == Status::Ok);
    CHECK_EQ(r.get("/motors/1/mode"), "\"target\"");
    r.settle();
    CHECK_EQ(r.get("/motors/1/mode"), "\"target\"");  // held there
    r.motor.setSpeed(0);
    CHECK_EQ(r.get("/motors/1/mode"), "\"none\"");
    r.tick(2);
    CHECK(r.motor.moveDegrees(10, 30, 60));
    CHECK_EQ(r.get("/motors/1/mode"), "\"move\"");
    // Disabled underneath with a speed asked: nothing moves it.
    r.motor.setSpeed(30);
    r.tick(3);
    r.motor.stop();
    CHECK(r.motor.state() == ChoreoState::Halted);
    CHECK_EQ(r.get("/motors/1/mode"), "\"none\"");
}

TEST(a_problem_is_said_and_goes_away) {
    // DRV_STATUS (0x6F): bit 26 is the temperature warning, bit 27 a short.
    ChoreoRig r;
    r.tick(20);
    CHECK_EQ(r.motor.problem(), std::string());

    uint32_t& status = r.chip.regs[0x6F];
    const uint32_t clear = status;
    status = clear | (1u << 26);
    r.tick(20);
    CHECK(r.motor.problem().find("getting too hot") != std::string::npos);
    status = clear | (1u << 27);
    r.tick(20);
    CHECK(r.motor.problem().find("Short circuit to ground") != std::string::npos);
    status = clear;
    r.tick(20);
    CHECK_EQ(r.motor.problem(), std::string());

    // Disabled while it moves: steps lost, until a re-zero.
    CHECK(r.set("/motors/1/target", "90") == tesser::Status::Ok);
    r.tick(3);
    r.motor.stop();
    r.tick(3);
    CHECK(r.motor.problem().find("Position lost") != std::string::npos);
    CHECK(r.set("/motors/1/target", "0") == tesser::Status::Ok);  // enabled, waiting
    r.tick(3);
    CHECK(r.motor.zeroPosition());
    CHECK_EQ(r.motor.problem(), std::string());

    r.chip.powered = false;
    r.tick(20);
    CHECK(r.motor.problem().find("doesn't answer") != std::string::npos);
}

TEST(every_problem_is_listed) {
    ChoreoRig r;
    r.tick(20);
    r.chip.regs[0x6F] |= (1u << 27) | (1u << 25);  // a short to ground, too hot
    r.chip.regs[0x01] |= 1u << 2;                  // GSTAT: the charge pump's undervoltage
    r.tick(40);
    const std::string all = r.get("/motors/1/problem");
    CHECK(all.find("no motor supply") != std::string::npos);
    CHECK(all.find("Short circuit to ground") != std::string::npos);
    CHECK(all.find("too hot and shut") != std::string::npos);
}

TEST(an_open_load_is_believed_while_turning_only) {
    ChoreoRig r;
    const uint32_t kOpen = 1u << 29, kStandstill = 1u << 31;  // DRV_STATUS: ola, stst
    uint32_t& status = r.chip.regs[0x6F];
    auto turn = [&r](int ticks) {
        for (int i = 0; i < ticks; ++i) {
            r.output.pump(500);
            r.tick();
        }
    };
    status |= kOpen | kStandstill;  // at standstill the flag says nothing
    r.tick(100);
    CHECK_EQ(r.motor.problem(), std::string());

    CHECK(r.set("/motors/1/speed", "30") == tesser::Status::Ok);
    status &= ~(kOpen | kStandstill);
    turn(20);
    status |= kOpen;
    turn(10);  // 0.2 s: a blink
    CHECK_EQ(r.motor.problem(), std::string());
    turn(30);
    CHECK(r.motor.problem().find("Open load") != std::string::npos);
    // Kept once stopped, gone once it turns without.
    status = (status & ~kOpen) | kStandstill;
    CHECK(r.set("/motors/1/speed", "0") == tesser::Status::Ok);
    turn(100);
    CHECK(r.motor.problem().find("Open load") != std::string::npos);
    CHECK(r.set("/motors/1/speed", "30") == tesser::Status::Ok);
    status &= ~kStandstill;
    turn(60);
    CHECK_EQ(r.motor.problem(), std::string());
}

TEST(a_driver_that_lost_its_power_stops_its_motor_and_says_so) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/speed", "30") == tesser::Status::Ok);
    r.tick(10);
    CHECK(r.motor.state() == ChoreoState::Running);
    r.chip.powerOn();
    r.tick(100);
    CHECK(r.motor.state() == ChoreoState::Halted);
    CHECK(r.motor.problem().find("lost its power") != std::string::npos);
    CHECK(r.motor.problem().find("Position lost") != std::string::npos);
    // Written again, it turns again.
    CHECK(r.set("/motors/1/speed", "30") == tesser::Status::Ok);
    r.tick(20);
    CHECK(r.motor.state() == ChoreoState::Running);
    CHECK(r.driver.enabled());
    CHECK(r.motor.problem().find("lost its power") == std::string::npos);
    // Disabled on purpose isn't a problem of the driver.
    r.motor.stop();
    r.tick(5);
    CHECK(r.motor.problem().find("driver") == std::string::npos);
}

TEST(the_position_follows_a_turning_motor) {
    ChoreoRig r;
    CHECK(r.set("/motors/1/speed", "60") == tesser::Status::Ok);
    float last = 0;
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 10; ++j) {
            r.output.pump(1000);
            r.tick();
        }
        CHECK(r.motor.state() == ChoreoState::Running);
        CHECK(r.motor.position() > last);
        last = r.motor.position();
    }
}
