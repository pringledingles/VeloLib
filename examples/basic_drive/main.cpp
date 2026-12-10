// VeloLib — examples/basic_drive/main.cpp
// Minimal motor-encoder localization + coordinate autonomous.
// Build inside a PROS project with VeloLib installed (see README).
//
//  _600px wide tank bot, 3.25" wheels, 1:1 external gearing, no IMU required.
#include "main.h"
#include "velolib/api.hpp"

pros::MotorGroup leftMotors ({-1, -2});   // minus = reversed mounting
pros::MotorGroup rightMotors({3, 4});

velolib::ProsSideEncoder lEnc(leftMotors);
velolib::ProsSideEncoder rEnc(rightMotors);
velolib::ProsPower      power(leftMotors, rightMotors);

velolib::DrivetrainGeometry geom;         // EDIT THESE THREE NUMBERS:
double TRACK_WIDTH_IN  = 12.5;            // Contact-patch to contact-patch
double WHEEL_DIAMETER  = 3.25;            // driven wheel outside diameter
double GEAR_RATIO      = 1.0;             // motor revs per wheel rev

velolib::Chassis chassis(lEnc, rEnc, power,
                         {TRACK_WIDTH_IN, WHEEL_DIAMETER, GEAR_RATIO});

void initialize() {
    chassis.calibrate(/*calibrateImu=*/false);  // encoder-only mode
}

void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(24, 0, 3000).wait();   // 24 in forward
    chassis.turnToHeading(90, 1500).wait();    // CCW quarter turn
    chassis.moveToPoint(24, 24, 3000).wait();
}

void opcontrol() {
    pros::Controller ctl(pros::E_CONTROLLER_MASTER);
    while (true) {
        chassis.arcade(ctl.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                       ctl.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        pros::delay(10);
    }
}
