#pragma once

// The application's trees (docs/DESIGN.md section 6), found by
// argument-dependent lookup: api.mount("motors", motors).

#include <functional>

#include "motophonique/motor.h"
#include "tesser/api.h"
#include "tesser/node.h"
#include "tessermotion/motion.h"

namespace motophonique {

// The board's motors, /motors/1 to /motors/<count>.
struct Motors {
    static constexpr int kMax = 8;
    Motor* items;
    int count;

    // Every speed to 0: each motor ramps down and holds.
    void stopAll();
};

struct MoveRequest {
    float degrees = 90;
};

struct PingPongRequest {
    float span = 180;
};

void describe(tesser::Object& o, MoveRequest& request);
void describe(tesser::Object& o, PingPongRequest& request);
void describe(tesser::Object& o, Motor& motor);
void describe(tesser::Object& o, Motors& motors);

// The device's sections, in menu order, with their labels, icons and menu
// groups: /motors, then each motor's driver (/drivers/n, its chip and its
// step and direction generator) and the control loop's statistics (/motion)
// under "Hardware"; each speed's writer tracked, so a lost master's motors
// stop (docs/DESIGN.md section 5.3: call api.writerLost() when a device is
// lost). Before Device::begin(). The drive's chip tree lives under /drivers;
// an optional motor tree adds the step and direction generator that drives
// it, under /drivers/n/step.
using DriveTree = std::function<void(tesser::Object& o, int index)>;
using MotorDriveTree = DriveTree;
void mountTree(tesser::Api& api, Motors& motors, tessermotion::Motion& motion, const DriveTree& describeDrive,
               const MotorDriveTree& describeMotorDrive = {});

}  // namespace motophonique
