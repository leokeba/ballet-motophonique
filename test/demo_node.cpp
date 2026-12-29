// A host node serving the app's real tree (two step/dir motors on TMC5160s, as
// on Leo's board) over stdin/stdout, so the UI can be driven and screenshotted
// without a board (DESIGN section 10): TesserUI's web/scripts/device.mjs serves
// it with --exe. device.mjs runs it with --clients: each line is "<client>
// <envelope>", and client 0 carries the HTTP requests (TesserUI's
// test/demo_main.cpp does the same). The fake pulse outputs play in real
// time. DEMO_FAULTS=1 in the environment gives motor 2's driver faults.
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <map>
#include <memory>
#include <string>

#include "Motophonique.h"
#include "TesserAPI.h"
#include "TesserMotion.h"
#include "fake_hw.h"
#include "fake_tmc.h"
#include "tesserui/views.h"

namespace {

constexpr int kMotors = 2;
// As board.h wires them: one SPI bus, a chip select and a STEP/DIR pair each.
constexpr int kChipSelect[kMotors] = {5, 16};
constexpr int kSteps[kMotors] = {21, 4};
constexpr int kDirs[kMotors] = {17, 15};

struct Client {
    Client(tesser::Api& api, long id)
        : prefix(std::to_string(id) + " "), line(api, [this](const char* data, size_t len) {
              out.append(data, len);
              size_t nl;
              while ((nl = out.find('\n')) != std::string::npos) {
                  fwrite(prefix.data(), 1, prefix.size(), stdout);
                  fwrite(out.data(), 1, nl + 1, stdout);
                  out.erase(0, nl + 1);
              }
              fflush(stdout);
          }) {}
    std::string prefix;
    std::string out;
    tesser::LineTransport line;
};

}  // namespace

int main(int argc, char** argv) {
    bool clients = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--clients") == 0) clients = true;
    }

    static fake::Gpio gpio;
    static fake::Spi bus;
    static fake::Tmc5160 chip[kMotors];
    static tessermotion::Tmc5160 driver[kMotors] = {
        tessermotion::Tmc5160{bus, tessermotion::Tmc5160Config{kChipSelect[0], -1}, &gpio},
        tessermotion::Tmc5160{bus, tessermotion::Tmc5160Config{kChipSelect[1], -1}, &gpio},
    };
    static fake::PulseOutput output[kMotors];
    static tessermotion::StepDirGroup group{22, &gpio};
    static tessermotion::StepDirMotor stepper[kMotors] = {
        tessermotion::StepDirMotor{output[0], driver[0], group,
                                   tessermotion::StepDirConfig{kSteps[0], kDirs[0]}, &gpio},
        tessermotion::StepDirMotor{output[1], driver[1], group,
                                   tessermotion::StepDirConfig{kSteps[1], kDirs[1]}, &gpio},
    };
    static motophonique::Motor motor[kMotors] = {
        motophonique::Motor{stepper[0], &driver[0], "motor 1", &stepper[0]},
        motophonique::Motor{stepper[1], &driver[1], "motor 2", &stepper[1]},
    };
    static motophonique::Motors motors{motor, kMotors};
    static tessermotion::Motion motion;
    static tesser::Api api;

    motion.add(group);
    for (int i = 0; i < kMotors; i++) {
        chip[i].stepDir = true;
        chip[i].powerOn();  // reads the strap
        chip[i].attach(bus, kChipSelect[i]);
        driver[i].settings.microsteps = motophonique::kFactoryMicrosteps;
        if (!group.add(stepper[i])) return 1;
        motion.add(driver[i]);
        motion.add(motor[i]);
        motion.add(stepper[i]);
        motor[i].settings.coastMs = 0;
        motor[i].settings.settleMs = 0;
    }
    // driver and stepper are statics: no capture needed.
    motophonique::mountTree(
        api, motors, motion, [](tesser::Object& o, int i) { tessermotion::describe(o, driver[i]); },
        [](tesser::Object& o, int i) { tessermotion::describe(o, stepper[i]); });
    static tesserui::Views views(api);
    motophonique::addViews(views, motors);
    // A check page, not the device's own: the motors side by side, as a show's
    // view of them would be (TesserUI's #/v/motors), for screenshots.
    views.page("motors", "Motors, side by side").icon("motor").node("/motors/1").node("/motors/2");
    motion.begin();
    if (getenv("DEMO_FAULTS")) {
        // Motor 2's driver: a short to ground, hot, an open load, no motor supply.
        chip[1].regs[0x6F] |= (1u << 27) | (1u << 26) | (1u << 29);
        chip[1].regs[0x6F] &= ~(1u << 31);  // not at standstill: an open load counts while it turns
        chip[1].regs[0x01] |= 1u << 2;
    }

    fprintf(stderr, "app demo node: %d step/dir motors on TMC5160s%s\n", kMotors, clients ? ", --clients" : "");

    std::map<long, std::unique_ptr<Client>> byId;
    std::string pending;
    auto dispatch = [&](const std::string& in) {
        char* rest = nullptr;
        long id = strtol(in.c_str(), &rest, 10);
        if (rest == in.c_str() || *rest != ' ') return;
        std::string body(rest + 1);
        if (body == "close") {
            byId.erase(id);
            return;
        }
        auto& c = byId[id];
        if (!c) c.reset(new Client(api, id));
        body += '\n';
        c->line.feed(body.data(), body.size());
    };

    char buf[4096];
    uint32_t nowMs = 1000;
    for (;;) {
        struct pollfd pfd = {0, POLLIN, 0};
        int ready = poll(&pfd, 1, 20);
        if (ready < 0 && errno != EINTR) break;
        if (ready > 0) {
            ssize_t n = read(0, buf, sizeof(buf));
            if (n == 0) break;
            if (n < 0 && errno != EINTR && errno != EAGAIN) break;
            if (n > 0) {
                if (!clients) {
                    // One client with no prefix.
                    auto& c = byId[0];
                    if (!c) c.reset(new Client(api, 0));
                    std::string body(buf, static_cast<size_t>(n));
                    size_t nl;
                    while ((nl = body.find('\n')) != std::string::npos) {
                        c->line.feed(body.data(), nl + 1);
                        body.erase(0, nl + 1);
                    }
                } else {
                    pending.append(buf, static_cast<size_t>(n));
                    size_t nl;
                    while ((nl = pending.find('\n')) != std::string::npos) {
                        dispatch(pending.substr(0, nl));
                        pending.erase(0, nl + 1);
                    }
                }
            }
        }
        nowMs += 20;
        fake::now = static_cast<uint64_t>(nowMs) * 1000;
        motion.step(fake::now);
        // The pulses 20 ms play at the speed now, as a board's output would.
        for (int i = 0; i < kMotors; i++) {
            const float speed = stepper[i].actualVelocity();
            output[i].pump(1 + static_cast<size_t>((speed < 0 ? -speed : speed) * 0.02f));
        }
        api.poll(nowMs);
    }
    byId.clear();
    return 0;
}