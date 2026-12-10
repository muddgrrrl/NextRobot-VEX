#include "vision.hpp"
#include "nearby.hpp"
#include "robot-config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace robot_config;

namespace {
constexpr int grabMm = 48;
constexpr int midwayMm = 250;
constexpr int maxMm = 350;
constexpr double aimBias = -2.0;
enum class Stage { Idle, Acquire, Approach, Closing };
Stage stage = Stage::Idle;
uint32_t started, lastSeen, closedAt;
int initialHeight, classId, lastRange;
bool trackingPin;

void stopDrive() {
    leftDrive.brake();
    rightDrive.brake();
}

void begin() {
    stopDrive();
    started = pros::millis();
    stage = Stage::Acquire;
}

enum class Outcome { Running, Failed, Closed };

Outcome finish(Outcome result) {
    stopDrive();
    stage = Stage::Idle;
    return result;
}

// Called every driver cycle so the sticks, lift, toggle and cancel button stay responsive.
Outcome step(uint32_t timeout) {
    const auto now = pros::millis();
    if (pros::competition::is_disabled() || now - started >= timeout)
        return finish(Outcome::Failed);
    if (stage == Stage::Closing)
        return now - closedAt >= 250 ? finish(Outcome::Closed) : Outcome::Running;

    auto frame = nearby::read();
    if (stage == Stage::Acquire) {
        if (!frame.pin && !frame.cup) {
            if (now - started > 600) return finish(Outcome::Failed);
            return Outcome::Running;
        }
        trackingPin = frame.pin && (!frame.cup || frame.pin->height >= frame.cup->height);
        const auto& first = trackingPin ? *frame.pin : *frame.cup;
        initialHeight = first.height;
        classId = first.classId;
        lastRange = first.rangeMm;
        lastSeen = now;
        clawPiston.extend();
        stage = Stage::Approach;
    }

    int mm = clawdistance.get_distance();
    if (mm <= 0 || mm > maxMm || mm > lastRange + 60) return finish(Outcome::Failed);
    lastRange = mm;
    const auto& target = trackingPin ? frame.pin : frame.cup;
    double angle = 0;
    if (target) {
        if (target->classId != classId || target->height * 10 < initialHeight * 7)
            return finish(Outcome::Failed);
        lastSeen = now;
        angle = (target->x - 160) * 74.0 / 320 + aimBias;
    } else if (now - lastSeen > 350) {
        return finish(Outcome::Failed);
    } else if (mm > 100) {
        stopDrive();
        return Outcome::Running;
    }

    // Re-aim throughout the approach. Only allow a short blind finish inside the claw.
    if (mm <= grabMm) {
        stopDrive();
        clawPiston.retract();
        closedAt = now;
        stage = Stage::Closing;
    } else if (std::abs(angle) > 2.5) {
        int power = std::clamp(int(std::abs(angle) * 2), 16, 36);
        if (angle < 0) power = -power;
        leftDrive.move(power);
        rightDrive.move(-power);
    } else {
        int power = std::clamp((mm - grabMm) / 3, 20, mm > midwayMm ? 70 : 42);
        leftDrive.move(power);
        rightDrive.move(power);
    }
    return Outcome::Running;
}
}

void cancelGrab() {
    if (stage != Stage::Idle) finish(Outcome::Failed);
}

bool updateGrab(int forward, int turn) {
    bool pressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);
    if (std::abs(forward) > 10 || std::abs(turn) > 10 ||
        controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) ||
        (pressed && stage != Stage::Idle)) {
        cancelGrab();
        return false;
    }
    if (pressed) {
        begin();
        controller.print(0, 0, "Looking for stack  ");
    }
    if (stage == Stage::Idle) return false;
    auto outcome = step(4000);
    if (outcome != Outcome::Running)
        controller.print(0, 0, outcome == Outcome::Closed ? "Claw closed        " : "Grab stopped       ");
    return true;
}

bool grab_pin(int timeout_ms) {
    if (timeout_ms <= 0) return false;
    begin();
    while (true) {
        auto outcome = step(timeout_ms);
        if (outcome != Outcome::Running) return outcome == Outcome::Closed;
        pros::delay(20);
    }
}

bool look_for_goal_tag(double& degrees, int wait_ms) {
    auto start = pros::millis();
    do {
        auto frame = nearby::read();
        if (frame.tagDegrees) {
            degrees = *frame.tagDegrees;
            return true;
        }
        pros::delay(20);
    } while (pros::millis() - start < static_cast<unsigned>(wait_ms));
    return false;
}

void grab_pin_test() {
    for (int i = 0; i < 6; ++i) {
        auto frame = nearby::read();
        std::printf("Distance %d mm, tag %d, offset %.1f deg\n", frame.distance,
                    frame.tagId, frame.tagDegrees.value_or(0));
        for (const auto& target : {frame.pin, frame.cup}) {
            if (target)
                std::printf("id %d center (%d,%d) size %dx%d score %d\n", target->classId,
                            target->x, target->y, target->width, target->height, target->score);
        }
        pros::delay(500);
    }
    std::printf("Grab test: %s\n", grab_pin() ? "claw closed" : "stopped");
}

void print_ports()
 {
	std::printf("===== PORTS =====\n");
	for (int port = 1; port <= 21; port++) {
		const char* name = "unknown";
		switch (pros::c::get_plugged_type(port)) {
		case pros::c::E_DEVICE_NONE: name = "-"; break;
		case pros::c::E_DEVICE_MOTOR: name = "MOTOR"; break;
		case pros::c::E_DEVICE_ROTATION: name = "ROTATION"; break;
		case pros::c::E_DEVICE_IMU: name = "IMU"; break;
		case pros::c::E_DEVICE_DISTANCE: name = "DISTANCE"; break;
		case pros::c::E_DEVICE_RADIO: name = "RADIO"; break;
		case pros::c::E_DEVICE_VISION: name = "VISION (old)"; break;
		case pros::c::E_DEVICE_ADI: name = "3-WIRE EXPANDER"; break;
		case pros::c::E_DEVICE_OPTICAL: name = "OPTICAL"; break;
		case pros::c::E_DEVICE_GPS: name = "GPS"; break;
		case pros::c::E_DEVICE_AIVISION: name = "AI VISION"; break;
		case pros::c::E_DEVICE_SERIAL: name = "SERIAL"; break;
		default: break;
		}
		std::printf("port %2d: %s\n", port, name);
	}
}
