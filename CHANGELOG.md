# Changelog

## 0.1.0-alpha (2026-12-10)
Initial public scaffold.
- Differential odometry from drivetrain motor encoders (midpoint-arc exact)
- Optional IMU complementary fusion w/ dynamic weight
- PID w/ anti-windup, derivative-on-measurement, slew; ExitCondition
- Chassis: calibrate/setPose/getPose/moveToPoint/turnToHeading/turnToPoint,
  async MotionHandles (cancel/wait/isSettled), tank/arcade
- Calibration calculators (wheel dia, track width, gear sanity, slip)
- 56-assertion host test suite incl. simulation scenario; PROS-adapters
  guarded by VELOLIB_PROS (kernel 4.2.x targeted)
Known gaps: boomerang/pure-pursuit/tracking-wheels pending v0.2. No physical-
robot validation — alpha label intentional.
