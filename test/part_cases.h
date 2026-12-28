// A motor playing its own part of the master's recording (docs/DESIGN.md
// section 5.5): a TesserKIT device on its fake platform, with its Files,
// NetworkClock and Timeline, and the motor on TesserMotion's fake TMC5160 and
// pulse output, its control loop at 50 Hz.
#pragma once

#include <stdio.h>
#include <sys/stat.h>

#include <string>

#include "choreography_cases.h"
#include "fake_platform.h"
#include "tesserkit/files.h"
#include "tesserkit/network_clock.h"
#include "tesserkit/timeline.h"

namespace {

struct PartRig {
    fake::Platform fake;
    tesser::MemoryStorage storage;
    tesserkit::Device dev{"Motors"};
    tesserkit::NetworkClock clock{dev, nullptr};
    tesserkit::Files files{dev};
    tesserkit::Timeline part{dev, "part"};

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
    uint32_t ms = 1000;

    PartRig() {
        fake.install(dev);
        fake.core.now = ms;
        dev.task(false);
        dev.storage(storage);
        clock.reference("this");
        files.root(fake.fs.dir.c_str());
        chip.stepDir = true;
        chip.attach(bus, 5);
        driver.settings.microsteps = 16;
        CHECK(group.add(stepper));
        motion.add(group);
        motion.add(driver);
        motion.add(motor);
        motion.add(stepper);
        motophonique::mountTree(dev.api(), motors, motion,
                                [this](tesser::Object& o, int) { tessermotion::describe(o, driver); },
                                [this](tesser::Object& o, int) { tessermotion::describe(o, stepper); });
        motor.settings.coastMs = 0;
        motor.settings.settleMs = 0;
        CHECK(dev.begin());
        fake::now = ms * 1000ull;
        motion.begin();
        run(500);
    }

    // `forMs` milliseconds of the device's loop, and the control loop's ticks.
    void run(uint32_t forMs) {
        for (uint32_t i = 0; i < forMs; i++) {
            ms++;
            fake.core.now = ms;
            fake::now = ms * 1000ull;
            dev.loop();
            if (ms % 20 == 0) {
                output.pump(1000000);
                motion.step(fake::now);
            }
        }
    }
    void write(const char* text) {
        std::string dir = fake.fs.dir + "/timelines";
        mkdir(dir.c_str(), 0755);
        FILE* f = fopen((dir + "/part.tl").c_str(), "w");
        CHECK(f != nullptr);
        if (!f) return;
        fputs(text, f);
        fclose(f);
    }
    tesser::Status set(const char* path, const char* body, const tesser::PeerAddress* device = nullptr) {
        JsonDocument doc;
        deserializeJson(doc, body);
        tesser::Request request;
        request.op = tesser::Op::Set;
        request.path = path;
        request.body = doc.as<JsonVariantConst>();
        request.client.authenticated = true;
        request.client.access = tesser::Access::Admin;
        if (device) {
            for (uint8_t i = 0; i < device->length; i++) request.client.device[i] = device->bytes[i];
            request.client.deviceLength = device->length;
        }
        tesser::StringReply reply;
        dev.api().handle(request, reply);
        return reply.status;
    }
    std::string get(const char* path) {
        tesser::Request request;
        request.op = tesser::Op::Get;
        request.path = path;
        request.client.authenticated = true;
        request.client.access = tesser::Access::Admin;
        tesser::StringReply reply;
        dev.api().handle(request, reply);
        return reply.body;
    }
    // As the master does: from it, `leadMs` ahead on the network's time.
    void play(int leadMs) {
        tesser::PeerAddress master = masterDevice();
        uint64_t at = static_cast<uint64_t>(static_cast<int64_t>(clock.networkTimeUs()) + leadMs * 1000ll);
        CHECK(set("/part/play", ("{\"at\":" + std::to_string(at) + "}").c_str(), &master) == tesser::Status::Ok);
    }
    // Runs until the motor's speed is `rpm`; how long it took.
    uint32_t until(float rpm, uint32_t limit = 3000) {
        uint32_t from = ms;
        while (ms - from < limit && !near(motor.speed(), rpm, 0.001)) run(1);
        return ms - from;
    }
};

}  // namespace

TEST(part_turns_the_motor_at_its_times) {
    PartRig r;
    r.write("0 /motors/1/speed 20\n400 /motors/1/speed -15.5\n900 /motors/1/speed 0\n1000 /part {}\n");
    r.play(300);
    CHECK(near(r.until(20), 300, 2));
    r.run(100);
    CHECK(r.motor.state() == ChoreoState::Running);
    CHECK(r.output.running());
    CHECK(near(r.until(-15.5f), 300, 2));
    CHECK(near(r.until(0), 500, 2));
    CHECK_EQ(r.get("/part/missed"), "0");
    r.run(1500);
    CHECK_EQ(r.get("/part/state"), "\"ended\"");
    CHECK(r.motor.state() == ChoreoState::Holding);
}

TEST(part_moves_to_targets_and_ping_pongs_unsaved) {
    PartRig r;
    CHECK(r.set("/motors/1/moveSpeed", "45") == tesser::Status::Ok);
    r.run(3000);  // stored
    r.write("0 /motors/1/moveSpeed 60\n0 /motors/1/target 40\n800 /motors/1/pingPong/on true\n"
            "1400 /motors/1/pingPong/on false\n1500 /part {}\n");
    r.play(100);
    r.run(500);
    CHECK_EQ(r.motor.targetDegrees(), 40.0f);
    CHECK_EQ(r.motor.settings.moveSpeed, 60.0f);
    r.run(250);
    CHECK(near(r.motor.position(), 40, 0.2));
    r.run(300);
    CHECK(r.motor.pingPongOn());
    r.run(3000);
    CHECK(!r.motor.pingPongOn());
    // What the part set is not what a restart finds.
    std::string stored;
    CHECK(r.storage.load("motors", stored));
    CHECK(stored.find("\"moveSpeed\":45") != std::string::npos);
}

TEST(part_stopped_by_its_master_keeps_the_motor_as_it_is) {
    PartRig r;
    r.write("0 /motors/1/speed 20\n500 /motors/1/speed 40\n1000 /part {}\n");
    r.play(100);
    r.run(300);
    tesser::PeerAddress master = masterDevice();
    CHECK(r.set("/part/stop", "null", &master) == tesser::Status::Ok);
    r.run(1000);
    // Each mapping's rest is the master's to write.
    CHECK_EQ(r.motor.speed(), 20.0f);
    CHECK(r.set("/motors/1/speed", "0", &master) == tesser::Status::Ok);
    r.run(1500);
    CHECK(r.motor.state() == ChoreoState::Holding);
}

TEST(part_of_a_lost_master_stops_and_so_does_the_motor) {
    PartRig r;
    r.write("0 /motors/1/speed 20\n500 /motors/1/speed 40\n1000 /part {}\n");
    r.play(100);
    r.run(300);
    CHECK_EQ(r.motor.speed(), 20.0f);
    r.dev.api().writerLost(masterDevice(), tesser::PeerLoss::Silent);
    r.run(1500);
    CHECK_EQ(r.motor.speed(), 0.0f);
    CHECK_EQ(r.get("/part/state"), "\"idle\"");
    CHECK(r.motor.state() == ChoreoState::Holding);
}

TEST(part_joined_late_takes_the_motor_where_it_is) {
    PartRig r;
    r.write("0 /motors/1/speed 20\n500 /motors/1/speed 40\n600 /motors/1/speed 25\n3000 /motors/1/speed 0\n");
    r.run(5000);
    r.play(-1500);  // back from a restart, in the middle of the part
    r.run(100);
    CHECK_EQ(r.motor.speed(), 25.0f);
    CHECK(near(r.until(0), 1400, 3));
}

TEST(part_playing_turns_nothing_during_an_update) {
    PartRig r;
    r.write("0 /motors/1/speed 20\n500 /motors/1/speed 40\n1000 /motors/1/speed 30\n2000 /part {}\n");
    r.play(100);
    r.run(300);
    CHECK(r.motor.state() == ChoreoState::Running);
    r.motors.block(true);  // as the firmware's onState()
    CHECK(!r.driver.enabled());
    CHECK(r.motor.state() == ChoreoState::Halted);
    r.run(500);
    CHECK_EQ(r.motor.speed(), 40.0f);  // written, and waiting
    CHECK(!r.driver.enabled());
    CHECK(!r.output.running());
    // The update failed: the motor takes what it was last asked.
    r.motors.block(false);
    r.run(100);
    CHECK(r.driver.enabled());
    CHECK(r.motor.state() == ChoreoState::Running);
}

TEST(blocked_motor_not_written_stays_halted) {
    PartRig r;
    CHECK(r.set("/motors/1/speed", "20") == tesser::Status::Ok);
    r.run(200);
    r.motors.block(true);
    r.motors.block(true);
    r.run(100);
    r.motors.block(false);
    r.run(500);
    CHECK(r.motor.state() == ChoreoState::Halted);  // no resume
    CHECK(!r.driver.enabled());
}
