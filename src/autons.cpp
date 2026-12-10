#include "autons.hpp"
#include "vision.hpp"
#include "robot-config.hpp"
using namespace robot_config;
#include <algorithm>



double heading_error(double target) {
	double error = target - chassis.getPose().theta;
	while (error > 180) error -= 360;
	while (error < -180) error += 360;
	return error;
}

void angular_test_turn(int target) {
	double overshoot = 0;
	const std::uint32_t startTime = pros::millis();

	chassis.turnToHeading(target, 1000);
	while (chassis.isInMotion()) {
		overshoot = std::max(overshoot, -heading_error(target));
		pros::delay(10);
	}
	const double seconds = (pros::millis() - startTime) / 1000.0;

	for (int i = 0; i < 30; i++) {
		overshoot = std::max(overshoot, -heading_error(target));
		pros::delay(10);
	}

	controller.print(2, 0, "%d e%.1f o%.1f %.1fs  ", target, heading_error(target), overshoot, seconds);
}

void approach_cup(int stop_mm, int timeout_ms) {
	const std::uint32_t start = pros::millis();

	while (pros::millis() - start < timeout_ms) {
		int mm = clawdistance.get_distance();
		if (mm <= stop_mm) break;

		int power = (mm - stop_mm) / 3;
		power = std::clamp(power, 20, 80);

		leftDrive.move(power);
		rightDrive.move(power);
		pros::delay(10);
	}

	leftDrive.brake();
	rightDrive.brake();
}

void move_lift(double target, int timeout_ms) {
	target = std::clamp(target, 0.0, LIFT_TOP);
	const std::uint32_t start = pros::millis();
	int stalledTime = 0;

	while (pros::millis() - start < timeout_ms) {
		double error = target - lift.get_position();
		if (std::abs(error) < 30) break; // Close enough.

		// Done if the lift has stopped moving (e.g. sitting on its hard stop).
		if (pros::millis() - start > 150 && std::abs(lift.get_actual_velocity()) < 5) {
			stalledTime += 10;
			if (stalledTime >= 80) break;
		} else {
			stalledTime = 0;
		}

		int power = std::clamp(static_cast<int>(error / 3), -127, 127);
		if (std::abs(power) < 40) power = error > 0 ? 40 : -40;

		lift.move(power);
		pros::delay(10);
	}

	lift.brake();
}

void lift_up(int timeout_ms) {
	move_lift(LIFT_TOP, timeout_ms);
}

// Drops the lift at full power. The bottom is a hard stop, so it doesn't need to slow down.
// Finishes as soon as it reaches the bottom or stops moving.
void lift_down(int timeout_ms) {
	const std::uint32_t start = pros::millis();
	int stalledTime = 0;

	while (pros::millis() - start < timeout_ms) {
		if (lift.get_position() < 30) break;

		if (pros::millis() - start > 100 && std::abs(lift.get_actual_velocity()) < 5) {
			stalledTime += 10;
			if (stalledTime >= 50) break;
		} else {
			stalledTime = 0;
		}

		lift.move(-127);
		pros::delay(10);
	}

	lift.brake();
}

void pid_angular_auton() {
	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

	chassis.setPose(0, 0, 0);
	angular_test_turn(90);
	pros::delay(4200);
	angular_test_turn(180);
	pros::delay(4200);
	angular_test_turn(270);
	pros::delay(4200);
	angular_test_turn(0);

	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}

void pid_lateral_auton() {
	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

	chassis.setPose(0, 0, 0);
	const double start = vertical_tracking_wheel.getDistanceTraveled();
	double maxDist = 0;
	const std::uint32_t startTime = pros::millis();

	chassis.moveToPoint(0, 24, 3000);
	while (chassis.isInMotion()) {
		maxDist = std::max(maxDist, vertical_tracking_wheel.getDistanceTraveled() - start);
		pros::delay(10);
	}
	const double seconds = (pros::millis() - startTime) / 1000.0;

	for (int i = 0; i < 30; i++) {
		maxDist = std::max(maxDist, vertical_tracking_wheel.getDistanceTraveled() - start);
		pros::delay(10);
	}
	const double finalDist = vertical_tracking_wheel.getDistanceTraveled() - start;

	controller.print(1, 0, "%.2f max%.2f %.1fs  ", finalDist, maxDist, seconds);

	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}
// Drives straight forward (or backward if inches is negative) from wherever the robot is facing.
void drive_forward(double inches, int timeout_ms, float maxSpeed = 127) {
	const lemlib::Pose p = chassis.getPose();
	const double rad = p.theta * M_PI / 180.0;
	chassis.moveToPoint(p.x + inches * std::sin(rad), p.y + inches * std::cos(rad), timeout_ms,
	                    {.forwards = inches > 0, .maxSpeed = maxSpeed, .minSpeed = 1});
	chassis.waitUntilDone();
}

// Uses the goal's AprilTag to check the robot is pointed at the goal, and fixes the angle with odom.
// If it can't see a tag, it trusts odom and carries on.
void check_goal_with_tag() {
	const double TAG_TARGET_DEG = 0; // Where the tag sits in the picture when lined up (+ = right). Tune.
	double degrees;
	if (!look_for_goal_tag(degrees, 300)) {
		controller.print(0, 0, "NO TAG          ");
		return;
	}
	const double error = degrees - TAG_TARGET_DEG;
	controller.print(0, 0, "TAG off %.1f     ", error);
	if (std::abs(error) > 1.5 && std::abs(error) < 15) { // Over 15 is probably the wrong tag: ignore it.
		chassis.turnToHeading(chassis.getPose().theta + error, 600);
		chassis.waitUntilDone();
	}
}

namespace {
// ---- MEASURE THESE ON THE FIELD (inches, from the spot against the wall after the toggle) ----
// +y = straight out from the wall, +x = to the robot's right. Heading 90 = facing right.
constexpr double GOAL_X = 18, GOAL_Y = 14.5, GOAL_HEADING = 90; // Where the robot stops to drop on the goal.
constexpr double GOAL_LOOK_BACK = 6; // Stop this far short of the goal to check the tag.
constexpr double PIN1_X = 30, PIN1_Y = 36; // First double-yellow cup + pin.
constexpr double PIN2_X = 30, PIN2_Y = 60; // Second double-yellow cup + pin. GUESS: measure it.
constexpr double PIN_LOOK_BACK = 12;       // Stop this far short of a pin to look at it.

// Lift heights (the number on controller line 2) to carry a stack so it's just above the top of the
// goal: STACK1 = on top of the preload, STACK2 = on top of that. GUESSES: measure them.
constexpr double STACK1_LIFT = 900;
constexpr double STACK2_LIFT = 1700;

// Odom to just short of the goal, tag check, then drive in. (Same moves that scored the preload.)
void drive_to_goal() {
	const double rad = GOAL_HEADING * M_PI / 180.0;
	chassis.moveToPose(GOAL_X - GOAL_LOOK_BACK * std::sin(rad), GOAL_Y - GOAL_LOOK_BACK * std::cos(rad),
	                   GOAL_HEADING, 2500, {.lead = 0.5, .maxSpeed = 70});
	chassis.waitUntilDone();
	check_goal_with_tag();
	drive_forward(GOAL_LOOK_BACK, 800, 50);
	leftDrive.brake();
	rightDrive.brake();
}

// Odom to a spot short of the pin, face it, then grab (vision aim + distance sensor).
// (Same moves that got to the first pin before.)
bool go_grab_pin(double x, double y) {
	const double dir = std::atan2(x - chassis.getPose().x, y - chassis.getPose().y);
	chassis.turnToPoint(x, y, 800);
	chassis.waitUntilDone();
	chassis.moveToPoint(x - PIN_LOOK_BACK * std::sin(dir), y - PIN_LOOK_BACK * std::cos(dir), 2000, {.maxSpeed = 80});
	chassis.waitUntilDone();
	chassis.turnToPoint(x, y, 600);
	chassis.waitUntilDone();
	const bool grabbed = grab_pin();
	controller.print(0, 0, grabbed ? "CLAW CLOSED         " : "NO PIN          ");
	return grabbed;
}
}

void driverwall_auton() {
	chassis.setPose(0, 0, 0);

	// 1-5. Toggle (same as sidewall). Unchanged from the version that worked.
	lift_up_for(350);
	chassis.moveToPoint(0, 8, 600);
	chassis.waitUntilDone();
	chassis.moveToPoint(0, 2, 1300, {.forwards = false, .maxSpeed = 50, .minSpeed = 1});
	lift_down();
	chassis.waitUntilDone();
	chassis.moveToPoint(0, -2, 800, {.forwards = false});
	chassis.waitUntilDone();
	lift_up_for(350); // Also lifts the preload up out of the camera's view.

	// 6-8. Drive to the goal and score the preload.
	chassis.setPose(0, 0, 0); // Reset against the wall.
	drive_to_goal();
	lift_down();
	clawPiston.extend(); // Open: drop the preload.
	pros::delay(200);

	// 9. Back away from the goal (claw open, lift down, ready to grab).
	drive_forward(-8, 800);

	// 10-11. Grab the first cup + pin.
	if (!go_grab_pin(PIN1_X, PIN1_Y)) return;

	// 12. Raise it to stack height, drive back to the goal, drop it on the preload.
	move_lift(STACK1_LIFT);
	drive_to_goal();
	clawPiston.extend();
	pros::delay(200);
	drive_forward(-8, 800);
	lift_down();

	// 13. Second cup + pin: grab, carry one level higher, drop.
	if (!go_grab_pin(PIN2_X, PIN2_Y)) return;
	move_lift(STACK2_LIFT);
	drive_to_goal();
	clawPiston.extend();
	pros::delay(200);
}

void classic_wall() {

	chassis.setPose(0, 0, 0);

	// 1. Lift up for 2 seconds.
	lift_up_for(350);

	// 2. Drive forward 5 inches.
	chassis.moveToPoint(0, 8, 900);
	chassis.waitUntilDone();

	// 3. Lift all the way down while slowly backing up. It only backs up to 2" from
	// the wall, so it can't hit the wall before the lift is down.
	chassis.moveToPoint(0, 2, 1300, {.forwards = false, .maxSpeed = 50, .minSpeed = 1});
	lift_down();
	chassis.waitUntilDone();

	// 4. Lift is down: drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, -2, 800, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for half a second
	lift_up_for(350);

	// 6. Drive forward a bit.
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPoint(0, 5, 1000);
	chassis.waitUntilDone();

}

void skills_auton() {
	chassis.setPose(0, 0, 0);

	chassis.moveToPoint(0, 80, 5000);
	chassis.waitUntilDone();
}


// Runs the lift up for a set time (stops early if it reaches the top).
void lift_up_for(int time_ms) {
	const std::uint32_t endTime = pros::millis() + time_ms;
	while (pros::millis() < endTime && lift.get_position() < LIFT_TOP) {
		lift.move(127);
		pros::delay(10);
	}
	lift.brake();
}

void only_toggle_auton() {

	chassis.setPose(0, 0, 0);

	// 1. Lift up for 2 seconds.
	lift_up_for(350);

	// 2. Drive forward 5 inches.
	chassis.moveToPoint(0, 8, 900);
	chassis.waitUntilDone();

	// 3. Lift all the way down while slowly backing up. It only backs up to 2" from
	// the wall, so it can't hit the wall before the lift is down.
	chassis.moveToPoint(0, 2, 1300, {.forwards = false, .maxSpeed = 50, .minSpeed = 1});
	lift_down();
	chassis.waitUntilDone();

	// 4. Lift is down: drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, -2, 800, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for half a second
	lift_up_for(350);

	// 6. Drive forward a bit.
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPoint(0, 5, 1000);
	chassis.waitUntilDone();
}

void sidewall() {
	const double GOAL_DISTANCE = 18; // How far to drive to the goal after turning.

	chassis.setPose(0, 0, 0);

	// 1. Lift up for a moment.
	lift_up_for(350);

	// 2. Drive forward.
	chassis.moveToPoint(0, 8, 600);
	chassis.waitUntilDone();

	// 3. Lift all the way down while slowly backing up. It only backs up to 2" from
	// the wall, so it can't hit the wall before the lift is down.
	chassis.moveToPoint(0, 2, 1300, {.forwards = false, .maxSpeed = 50, .minSpeed = 1});
	lift_down();
	chassis.waitUntilDone();

	// 4. Lift is down: drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, -2, 800, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for a moment.
	lift_up_for(350);

	// 6. Curve from the wall straight to the goal, ending facing left (270)
	// .lead sets how wide the curve is (lower = tighter/straighter)
	// minSpeed makes it stop at the goal instead of backing up to correct
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPose(-GOAL_DISTANCE, 14.5, 270, 3000, {.lead = 0.5, .maxSpeed = 60, .minSpeed = 1});
	chassis.waitUntilDone();
	leftDrive.brake();
	rightDrive.brake();

	// 7. Lift all the way down.
	lift_down();

	// 8. Open the claw to drop the preload.
	clawPiston.extend();
	pros::delay(300); // Give the piston time to open before the auton ends.
}
