// VeloLib — api.hpp — the only include users need.
#pragma once

/// Convenience header aggregating the public surface.
#include "velolib/types.hpp"
#include "velolib/odometry.hpp"
#include "velolib/pid.hpp"
#include "velolib/chassis.hpp"
#include "velolib/calibration.hpp"
#include "velolib/hal.hpp"

#ifdef VELOLIB_PROS
#include "velolib/pros_adapters.hpp"
#endif

/**
 * \mainpage VeloLib
 *
 * Motion control + motor-encoder localization for VEX V5 / PROS.
 *
 * \subsection quick Quick start
 * \code
 * #include "velolib/api.hpp"
 *
 * pros::MotorGroup left ({-1, -2});     // reversed polarity on ports 1,2
 * pros::MotorGroup right({3, 4});
 *
 * velolib::ProsSideEncoder lEnc(left), rEnc(right);
 * velolib::ProsPower     power(left, right);
 * velolib::DrivetrainGeometry geom;     // then set YOUR numbers:
 * geom.trackWidth   = 12.5;             // inches
 * geom.wheelDiameter= 3.25;             // inches
 * geom.gearRatio    = 1.0;              // motor revs per wheel rev
 *
 * velolib::Chassis chassis(lEnc, rEnc, power, geom);  // + optional ProsGyro
 *
 * void initialize() { chassis.calibrate(); }
 * void autonomous() {
 *     chassis.setPose(0, 0, 0);
 *     chassis.moveToPoint(24, 24, 3000).wait();
 *     chassis.turnToHeading(90, 2000).wait();
 * }
 * \endcode
 *
 * See docs/ARCHITECTURE.md for the math and the accuracy trade-offs of
 * motor-encoder-only localization.
 */
namespace velolib {}
