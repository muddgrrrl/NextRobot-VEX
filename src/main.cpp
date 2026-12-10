#include "robot-config.hpp"
#include "autons.hpp"
#include "nearby.hpp"
#include "gui.hpp"
#include "vision.hpp"
using namespace robot_config;

void autonomous() {
    cancelGrab();
    gui::cancelDriveTest();
    switch (selectedAuton.load()) {
        case Auton::None: return;
        case Auton::Driverwall: return driverwall_auton();
        case Auton::Sidewall: return sidewall();
        case Auton::ToggleOnly: return only_toggle_auton();
        case Auton::Classic: return classic_wall();
        case Auton::GrabTest: return grab_pin_test();
        case Auton::Skills: return skills_auton();
        case Auton::Lateral: return pid_lateral_auton();
        case Auton::Angular: return pid_angular_auton();
    }
}

ToggleColor read_color(pros::Optical& sensor) {
	if (sensor.get_proximity() < 150) return ToggleColor::NONE;

	double hue = sensor.get_hue();
	if (!std::isfinite(hue)) return ToggleColor::NONE;
	if (hue < 25 || hue > 330) return ToggleColor::RED;
	if (hue > 35 && hue < 80)  return ToggleColor::YELLOW;
	if (hue > 180 && hue < 260) return ToggleColor::BLUE;
	return ToggleColor::NONE;
}

// Uses the first sensor that sees something; if it sees nothing, checks the second one.
ToggleColor read_toggle_color() {
	ToggleColor color = read_color(optical_sensor);
	if (color != ToggleColor::NONE) return color;
	return read_color(optical_sensor2);
}

void initialize() {
	lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	lift.tare_position_all();
	toggle.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	optical_sensor.set_led_pwm(100);
	optical_sensor2.set_led_pwm(100);
	chassis.calibrate();
	nearby::start();
	print_ports();
	gui::initialize();
}
void disabled() {
    cancelGrab();
    gui::cancelDriveTest();
}
void competition_initialize() {}

void opcontrol() {
	cancelGrab();
	int screenLoops = 0;
	bool liftHomed = false;
	controller.clear();
	bool timedOut = false;
	bool flipping = false;
	std::uint32_t flipStart = 0;
	while (true) {

		int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		if (!controller.is_connected() || forward == PROS_ERR || turn == PROS_ERR) {
			cancelGrab();
			gui::cancelDriveTest();
			chassis.arcade(0, 0);
			lift.brake();
			toggle.brake();
			flipping = false;
			pros::delay(20);
			continue;
		}
		if (gui::updateDriveTest(forward, turn)) {
			cancelGrab();
		} else if (!updateGrab(forward, turn)) {
			chassis.arcade(forward, turn);
		}


		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
			lift.tare_position_all();
			liftHomed = true;
		}

		double liftPos = lift.get_position();
		bool liftAtTop = LIFT_TOP != 0 && (LIFT_TOP > 0 ? liftPos >= LIFT_TOP : liftPos <= LIFT_TOP);

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			if (liftAtTop) lift.brake(); else lift.move(127);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
			lift.move(-127);
		} else {
			lift.brake();
		}


		//claw controls: B flips the piston each press
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
			clawPiston.toggle();
		}

		ToggleColor color = read_toggle_color();

		const auto ourColor = currentAlliance.load();
		if (color == ToggleColor::NONE || color == ourColor) timedOut = false;
		if (!timedOut && !flipping && color != ToggleColor::NONE && color != ourColor) {
			flipping = true;
			flipStart = pros::millis();
		}

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			flipping = false;
			toggle.move(-127);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
			flipping = false;
			toggle.move(127);
		} else if (flipping) {
			if (color == ourColor || pros::millis() - flipStart > 2000) {
				timedOut = color != ourColor;
				flipping = false;
				toggle.brake();
			} else {
				toggle.move(-127);
			}
		} else {
			toggle.brake();
		}

		if (++screenLoops >= 10) {
			screenLoops = 0;
			controller.print(2, 0, "%4.0f  %s", liftPos, liftHomed ? " HOMED" : "NOHOME");
		}

		pros::delay(20);
	}
}
