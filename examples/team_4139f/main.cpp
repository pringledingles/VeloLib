#include "main.h"
#include "velolib/api.hpp"
#include "pros/misc.h"
#include <cmath>

// ═══════════════════════════════════════════════════════════════════════════
// 4139F — VeloLib port of the LemLib program (4139F Code/VeloA01)
// Differences from the LemLib original, by design:
//   • Odometry runs on DRIVETRAIN MOTORS ONLY — the horizontal/vertical
//     Rotation-sensor tracking wheels are not used (VeloLib v0.1 concept).
//     Accuracy expectations: good in open field, weaker under defensive
//     contact — see velolib/docs/ARCHITECTURE.md §5.
//   • moveToPose (boomerang) is v0.2; the pose move below is decomposed into
//     turn + straight move, which is exact for axis-aligned approaches.
//   • ExpoDriveCurve is not in v0.1 — arcade is linear. Add your own curve
//     in opcontrol if desired (one std::pow call).
// ═══════════════════════════════════════════════════════════════════════════

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups (unchanged from yourLEM program)
pros::MotorGroup leftMotors({-2, -3, -12}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({18, 19, 20},   pros::MotorGearset::blue);

pros::Motor      ClawMotor(1);
pros::MotorGroup cascadeMotor({-5, 16});
pros::Imu        imu(10);
pros::Optical    optical(4);
pros::Motor      Toggle(13);

// VeloLib geometry — blue cartridge = 600 rpm internal; your LemLib entry said
// "450 drivetrain rpm" which implies external gearing 600→450 ≈ 4:3 (1.333).
// motor revs per wheel rev = 450/600 external ratio ≈ 1.3333.
velolib::DrivetrainGeometry geometry {
    .trackWidth    = 11.5,   // in, from your LemLib Drivetrain()
    .wheelDiameter = 4.0,    // NEW_4 omnis (lemlib::Omniwheel::NEW_4)
    .gearRatio     = 600.0/450.0,  // internal-blue 600rpm geared to 450
    .slipFactorLeft  = 1.0,  // calibrate with examples/calibration when ready
    .slipFactorRight = 1.0,
};

velolib::ProsSideEncoder lEnc(leftMotors);
velolib::ProsSideEncoder rEnc(rightMotors);
velolib::ProsPower      power(leftMotors, rightMotors);
velolib::ProsGyro       gyro(imu);

velolib::Chassis chassis(lEnc, rEnc, power, geometry, &gyro);

// Controller tuning — translated from your LemLib ControllerSettings:
//   linear:  kP 10, kI 0, kD 3, windup 3, slew 20
//   angular: kP 2,  kI 0, kD 10, windup 3
// LemLib's small/large error+timeout pairs collapse into VeloLib's single
// ExitCondition(range, consecutive-count) — we use the small band, 10 ticks.
velolib::ControllerSettings& tuning = chassis.settings();
// (applied in initialize() so gains live in one tunable place)

// Color sorting — identical to your LemLib version (raw PROS optical sensor)
bool isRedDetected() {
    double hue = optical.get_hue();
    double sat = optical.get_saturation();
    return hue >= 0.0 && sat >= 0.2 && (hue <= 60.0 || hue >= 300.0);
}
bool isBlueDetected() {
    double hue = optical.get_hue();
    double sat = optical.get_saturation();
    return hue >= 180.0 && sat >= 0.2 && hue <= 260.0;
}

// Brain-screen pose logger (same idea as the LemLib screen task)
static void screenTaskFn(void*) {
    while (true) {
        const auto p = chassis.getPose();
        const auto t = chassis.getTwist();
        pros::lcd::print(0, "X: %.2f", p.x);
        pros::lcd::print(1, "Y: %.2f", p.y);
        pros::lcd::print(2, "Theta: %.2f", p.theta);
        pros::lcd::print(3, "v: %.1f in/s  odo: %.1f",
                         t.linearVel, t.distanceTraveled);
        pros::delay(50);
    }
}

void initialize() {
    pros::lcd::initialize();

    // apply your LemLib gains to VeloLib's controllers:
    tuning.lateral      = {/*kp*/ 10.0, /*ki*/ 0.0, /*kd*/ 3.0,
                           /*windup*/ 3.0, /*slew*/ 20.0};
    tuning.angular      = {/*kp*/ 2.0,  /*ki*/ 0.0, /*kd*/ 10.0,
                           /*windup*/ 3.0, /*slew*/ 0.0};
    tuning.settleDistIn = 1.0;    // lem small-error band (1")
    tuning.settleHeadDeg= 1.0;    // 1° heading band
    tuning.settleCount  = 10;     // 100 ms at 10 ms/tick

    chassis.calibrate(/*calibrateImu=*/true);   // must stay still ~2 s!
    optical.set_led_pwm(100);
    chassis.setPose(0, 0, 0);

    static pros::Task screenTask(screenTaskFn);
}

void disabled()            { chassis.cancelAll(); }
void competition_initialize() {}

// ─── AUTONOMOUS — same route as your LemLib version ────────────────────────
void autonomous() {
    // intake pre-score, exactly as in your original:
    ClawMotor.move(-127);
    pros::delay(250);
    cascadeMotor.move(67);
    pros::delay(1000);
    cascadeMotor.brake();
    Toggle.move(-63);
    while (!isBlueDetected()) pros::delay(10);
    Toggle.brake();
    pros::delay(1000);

    // LemLib: chassis.moveToPoint(0, 22, 1000);
    chassis.moveToPoint(0, 22, 1000).wait();
    pros::delay(250);

    // LemLib: chassis.turnToHeading(-90, 700);
    chassis.turnToHeading(-90, 700).wait();
    pros::delay(250);

    // LemLib: chassis.moveToPose(-20, 22, -90, 1250);
    // v0.1 decomposition: you're already facing -90° at (-0..0, 22), so this
    // pose move IS a straight lateral — moveToPoint suffices and is exact:
    chassis.moveToPoint(-20, 22, 1250).wait();
    pros::delay(1000);

    cascadeMotor.move(-67);
    pros::delay(700);
    cascadeMotor.brake();
    pros::delay(3000);
    cascadeMotor.brake();

    ClawMotor.move(127);
    pros::delay(500);

    // LemLib: chassis.moveToPoint(-0.5, 22, 1000, {.forwards = false});
    chassis.moveToPoint(-0.5, 22, 1000, {.forwards = false}).wait();
    pros::delay(1000);

    // LemLib: chassis.turnToHeading(0, 1000);
    chassis.turnToHeading(0, 1000).wait();
}

// ─── DRIVER CONTROL — identical semantics, arcade + toggles ───────────────
void opcontrol() {
    bool clawForward = false, clawBackward = false;
    bool prevR1 = false, prevR2 = false;

    while (true) {
        const int leftY  = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // LemLib: chassis.arcade(leftY, rightX);
        chassis.arcade(leftY, rightX);

        // CLAW toggle (R1/R2)
        const bool curR1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const bool curR2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        if (curR1 && !prevR1) { clawForward = !clawForward; clawBackward = false; }
        if (curR2 && !prevR2) { clawBackward = !clawBackward; clawForward = false; }
        prevR1 = curR1; prevR2 = curR2;

        if      (clawForward)  ClawMotor.move(127);
        else if (clawBackward) ClawMotor.move(-127);
        else                   ClawMotor.brake();

        // CASCADE hold (L1/L2)
        if      (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
            cascadeMotor.move(127);
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
            cascadeMotor.move(-127);
        else
            cascadeMotor.brake();

        // COLOR SORT — Y=color-run till blue, X=manual hold, A=abort
        static bool prevY=false, prevX=false, prevA=false;
        static bool colorRunning=false, xManual=false;
        const bool curY = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
        const bool curX = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
        const bool curA = controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);

        if (curA) {
            colorRunning = false; xManual = false; Toggle.brake();
        } else {
            if (prevA) Toggle.brake();
            if (curY && !prevY && !colorRunning && !curX) {
                colorRunning = true; Toggle.move(-63);
            }
            if (colorRunning && isBlueDetected()) {
                colorRunning = false; Toggle.brake();
            }
            if (curX && !prevX) {
                if (colorRunning) { colorRunning = false; xManual = false; Toggle.brake(); }
                else { xManual = true; Toggle.move(-63); }
            }
            if (!curX && prevX && xManual) { xManual = false; Toggle.brake(); }
        }
        prevY = curY; prevX = curX; prevA = curA;

        pros::delay(10);
    }
}
