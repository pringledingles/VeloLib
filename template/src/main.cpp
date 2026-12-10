/**
 * VeloLib — VEX V5 competition template (PROS kernel 4.2.x)
 * =========================================================
 * A complete, ready-to-tune starting point in the spirit of the popular
 * LemLib starter templates — but built on VeloLib's motor-encoder odometry
 * (no tracking wheels required).
 *
 * HOW TO USE THIS TEMPLATE
 * ------------------------
 * 1. Fill in HARDWARE MAP below (motor ports, signs, gear ratio, wheels).
 * 2. Measure track width + wheel diameter, enter in GEOMETRY.
 * 3. Flash, run initialize(), use the tuner screens (see opcontrol comments).
 * 4. Write your autonomous routes in AUTON SELECTOR at the bottom.
 *
 * Conventions (see velolib/docs/ARCHITECTURE.md):
 *   +X = toward opponent wall, +Y = towardSkills-field-left, θ CCW+ degrees
 */

#include "main.h"
#include "velolib/api.hpp"

// ═══════════════════════════ 1. HARDWARE MAP ═══════════════════════════════
// Negative port numbers = reversed motor orientation (adjust to your build).

pros::MotorGroup leftMotors ({
    -1, -2          // front-left, back-left
});

pros::MotorGroup rightMotors({
     3,  4          // front-right, back-right
});

// Optional but recommended: V5 inertial sensor on any port (set to match).
pros::Imu imu(11);

// ═══════════════════════════ 2. GEOMETRY ═══════════════════════════════════
// These describe YOUR physical robot. Measure twice, flash once.

velolib::DrivetrainGeometry geometry {
    .trackWidth    = 12.5,  // in: left-wheel-contact to right-wheel-contact
    .wheelDiameter = 3.25,  // in: outside diameter of driven wheels
    .gearRatio     = 1.0,   // motor revs per wheel rev (external gearing)
    .slipFactorLeft  = 1.0, // tune via examples/calibration (1.0 = trust fully)
    .slipFactorRight = 1.0,
};

// Adapter seams — VeloLib speaks to PROS only through these:
velolib::ProsSideEncoder lEnc(leftMotors);
velolib::ProsSideEncoder rEnc(rightMotors);
velolib::ProsPower      power(leftMotors, rightMotors);
velolib::ProsGyro       gyro(imu);

// The one robot object the rest of your code touches:
velolib::Chassis chassis(lEnc, rEnc, power, geometry, &gyro);

// ═══════════════════════ 3. CONTROLLER TUNING ══════════════════════════════
// Start with these, then raise P until oscillation, add D to damp, tiny I only
// if there's persistent steady-state error. All outputs are percent.

velolib::ControllerSettings& tuning = chassis.settings();
// tuning.lateral = {/*kp*/ 7.0, /*ki*/ 0.0, /*kd*/ 18.0, /*windup*/ 15, /*slew*/ 0};
// tuning.angular = {/*kp*/ 2.6, /*ki*/ 0.0, /*kd*/ 12.0, /*windup*/ 15, /*slew*/ 0};
// tuning.settleDistIn = 1.0;      // "close enough" band for point moves
// tuning.settleHeadDeg = 2.0;     // band for turns

// ═══════════════════════════ SCREEN TELEMETRY ══════════════════════════════
static lv_obj_t* posLabel = nullptr;

static void screenTaskFn(void*) {
    while (true) {
        if (posLabel) {
            const auto p = chassis.getPose();
            const auto t = chassis.getTwist();
            lv_label_set_text_fmt(posLabel,
                "x: %.2f  y: %.2f\nhdg: %.1f deg\nv: %.1f in/s  ω: %.1f deg/s\nodo: %.1f in",
                p.x, p.y, p.theta, t.linearVel, t.angularVel, t.distanceTraveled);
        }
        pros::delay(50);
    }
}

// ═══════════════════════════ COMPETENCE HOOKS ══════════════════════════════

void initialize() {
    pros::lcd::initialize();
    lv_obj_t* scr = lv_scr_act();
    posLabel = lv_label_create(scr);
    lv_obj_set_pos(posLabel, 10, 10);

    // Blocking IMU warmup (~2 s) — robot must be STILL during this.
    const bool ok = chassis.calibrate(/*calibrateImu=*/true);
    if (!ok) pros::lcd::set_text(1, "calibrate: check motors/geometry!");

    static pros::Task screenTask(screenTaskFn);   // dashboard forever
}

void disabled() {
    chassis.cancelAll();       // safety: kill motions when field disables
}

void competition_initialize() {
    // Match-start specifics (setting pose from a fixed starting spot goes here)
    chassis.setPose(0, 0, 0);
}

// ═══════════════════════════ AUTONOMOUS ════════════════════════════════════

static void autonScoreTwoGoals() {
    chassis.setPose(0, 0, 0);

    // Route sketch — replace with your own coordinates:
    chassis.moveToPoint( 24,  0, 2500, {.maxSpeedPct = 85}).wait();
    chassis.turnToHeading(90, 1200).wait();
    chassis.moveToPoint( 24, 24, 2500).wait();
    // (mechanism score calls would slot in here)

    chassis.moveToPoint(  0, 24, 2500, {.forwards = false}).wait();
    chassis.turnToHeading(180, 1200).wait();
}

static void autonSkillsTriangulate() {
    chassis.setPose(0, 0, 0);
    for (int leg = 0; leg < 3; ++leg) {
        constexpr double L = 30.0;
        const double a = degToRad(120.0 * leg);
        chassis.moveToPoint(L*std::cos(a), L*std::sin(a), 3000).wait();
        chassis.turnToHeading(120.0*leg + 120.0, 1000).wait();
    }
}

static void autonDoNothing() {}

void autonomous() {
    switch (selectorAuton()) {
        case 1:  autonScoreTwoGoals();     break;
        case 2:  autonSkillsTriangulate(); break;
        default: autonDoNothing();         break;
    }
}

// ═══════════════════════════ DRIVER CONTROL ════════════════════════════════

void opcontrol() {
    pros::Controller ctl(pros::E_CONTROLLER_MASTER);
    while (true) {
        chassis.arcade(ctl.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                       ctl.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        // Brake-toggle on A (hold = snappy stops; coast = finesse)
        static bool lastA = false;
        const bool a = ctl.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);
        if (a && !lastA) chassis.setBrakeMode(/*hold=*/false);
        lastA = a;
        pros::delay(10);
    }
}

// ═══════════════════ AUTON SELECTOR (brain touchscreen) ════════════════════
// Super-simple三-button chooser drawn before the match; queried in
// autonomous(). Swap for a richer selector when your routes multiply.

static int g_autonChoice = 0;
static lv_obj_t* btnLabels[3];

static lv_res_t autonBtnAction(lv_obj_t* btn) {
    for (int i = 0; i < 3; ++i)
        if (btn == btnLabels[i]) g_autonChoice = i;
    return LV_RES_OK;
}

int selectorAuton() { return g_autonChoice + 1; }

// Register buttons from initialize() once: create 3 lv_btn objects spanning
// the top of the screen, hooking autonBtnAction; labels "Score 2 goals",
// "Skills triangle", "Do nothing".
