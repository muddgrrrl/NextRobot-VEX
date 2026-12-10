#include "robot-config.hpp"

#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/optical.hpp"

namespace robot_config {
namespace {

    
// =============================================
// Motors and Sensors
// =============================================

// Drivetrain Motors
pros::MotorGroup leftDrive({1, 2});
pros::MotorGroup rightDrive({3, 4});

// Intake Motors
pros::Motor intakeFull(5);
pros::Motor intakeHalf(6);

// Lift
pros::MotorGroup lift({7, 8}); // Mirrored lift motors on ports 5 and 6.

//Pnumatics
pros::adi::DigitalOut clawPiston('A'); // Claw piston solenoid. Change 'A' to its real 3-wire port.

// Toggle Motors/Sensors
pros::MotorGroup toggle({9, 10}); // Mirrored toggle motors on ports 7 and 15.
pros::Optical optical_sensor(12);
pros::Optical optical_sensor2(13); 

// Position Sensors
pros::Imu imu(14);
pros::Rotation vertical_sensor(15);

// Variables
pros::Distance clawdistance(11);



// =============================================
// Drivetrain and Odometry
// =============================================
constexpr float trackWidth = 11.25F; // Inches between the left and right wheel centers.
constexpr float wheelDiameter = lemlib::Omniwheel::NEW_275;
constexpr float wheelRpm = 450.0F; // Wheel speed after external gearing.
constexpr float horizontalDrift = 2.0F;

lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, trackWidth, wheelDiameter, wheelRpm, horizontalDrift);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_sensor, lemlib::Omniwheel::NEW_275, 0);
lemlib::OdomSensors sensors(
    &vertical_tracking_wheel, // First vertical tracking wheel
    nullptr,                  // Second vertical tracking wheel
    nullptr,                  // First horizontal tracking wheel
    nullptr,                  // Second horizontal tracking wheel
    &imu
);

// =============================================
// PID Settings
// =============================================
const lemlib::ControllerSettings lateral_controller(
    10, 0, 3, // kP, kI, kD
    3,        // Integral windup range
    1, 100,   // Small error band (inches) and timeout (ms)
    3, 500,   // Large error band (inches) and timeout (ms)
    20        // Slew limit
);

const lemlib::ControllerSettings angular_controller(
    2, 0, 10, // kP, kI, kD
    3,        // Integral windup range
    1, 100,   // Small error band (degrees) and timeout (ms)
    3, 500,   // Large error band (degrees) and timeout (ms)
    0         // Slew limit (0 disables it)
);

} // namespace

// =============================================
// Chassis
// =============================================
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

} // namespace robot_config
