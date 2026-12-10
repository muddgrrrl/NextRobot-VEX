#pragma once

#include "main.h"
#include "lemlib/api.hpp"

#include <atomic>
namespace robot_config {

extern pros::MotorGroup leftDrive, rightDrive, lift;
extern pros::Motor intakeFull, intakeHalf;
extern pros::Controller controller;
extern const int cameraPort;
extern pros::Imu imu;
extern pros::Rotation vertical_sensor;
extern lemlib::TrackingWheel vertical_tracking_wheel;
extern lemlib::ControllerSettings lateral_controller, angular_controller;
extern lemlib::Chassis chassis;
extern pros::Distance clawdistance;
extern pros::adi::Pneumatics clawPiston;
inline constexpr double LIFT_TOP = 2451;

enum class ToggleColor {RED, YELLOW, BLUE, NONE};
extern std::atomic<ToggleColor> currentAlliance;
enum class Auton { None, Driverwall, Sidewall, ToggleOnly, Skills, Classic, GrabTest, Lateral, Angular };
extern std::atomic<Auton> selectedAuton;
extern pros::Optical optical_sensor, optical_sensor2;
extern pros::MotorGroup toggle;
}
