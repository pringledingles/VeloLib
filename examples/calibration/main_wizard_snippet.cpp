// VeloLib — examples/calibration/main.cpp
// Interactive wizard: measures wheel diameter & track width and PRINTS the
// suggested corrections (papers over nothing — shows raw math).
#include "main.h"
#include "velolib/api.hpp"
#include <cstdio>

extern velolib::Chassis chassis;            // from basic_drive pattern
extern velolib::DrivetrainGeometry geom;

static velolib::WheelDelta driveStraightCollect(velolib::ISideEncoder& l,
                                                velolib::ISideEncoder& r,
                                                velolib::EncoderScaler& sc,
                                                double powerPct, double seconds) {
    double cumL = 0, cumR = 0, lastL = l.positionDeg(), lastR = r.positionDeg();
    const auto t0 = pros::millis();
    while (pros::millis() - t0 < uint32_t(seconds * 1000)) {
        const double nl = l.positionDeg(), nr = r.positionDeg();
        cumL += sc.motorDegToInches(nl - lastL, true);
        cumR += sc.motorDegToInches(nr - lastR, false);
        lastL = nl; lastR = nr;
        // open-loop straight (errors mostly cancel over the distance)
        // assume power param drives both sides equally:
        extern void rawDrive(double, double);   // project helper
        rawDrive(powerPct, powerPct);
        pros::delay(10);
    }
    return {cumL, cumR, 0};
}

void runCalibrationWizard() {
    velolib::EncoderScaler sc(geom);

    puts("== CAL 1/2: wheel diameter ==");
    puts("Place bot at a taped start line, pointed straight down a measured");
    puts("corridor (suggest 96\"). Press any key...");
    getchar();
    // run 100% for fixed time; user measures actual distance tape-to-bot.
    (void)driveStraightCollect(chassisLeft(), chassisRight(), sc, 60, 2.0);
    double tape = 0; puts("Enter measured distance in inches:"); scanf("%lf", &tape);
    double reported = (chassis.getTwist().distanceTraveled);
    auto wd = velolib::calc::wheelDiameter(geom.wheelDiameter, tape, reported);
    printf("  reported=%.3f in  suggested diameter = %.4f (was %.3f)\n",
           wd.measured, wd.suggested, geom.wheelDiameter);
    geom.wheelDiameter = wd.suggested;

    puts("== CAL 2/2: track width ==");
    puts("Bot pivots 10 full turns in place. Using IMU if fitted, else a");
    puts("protractor on the ground. Enter TRUE degrees rotated:");
    double trueDeg = 360.0 * 10;
    // encSum from odometry during spin is in this project's helper; omitted
    double encSum = 0;
    printf("Enter encoder-summed degrees (printed by your telemetry loop): ");
    scanf("%lf", &encSum);
    auto tw = velolib::calc::trackWidth(geom.trackWidth, encSum, trueDeg);
    printf("  suggested track width = %.4f (was %.3f)\n",
           tw.suggested, geom.trackWidth);
    geom.trackWidth = tw.suggested;

    puts("Apply both in your geometry struct. Done.");
}
