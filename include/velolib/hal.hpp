// VeloLib — hal.hpp
// Hardware abstraction seams. The kinematic core never includes PROS; the
// adapters in pros_adapters.hpp/pp implement these interfaces with real PROS
// objects. Tests implement them synthetically. This keeps every equation in
// this library runnable — and falsifiable — on a laptop.
#pragma once
#include "velolib/types.hpp"

namespace velolib {

/// One drivetrain side's encoder stream, expressed at the MOTOR shaft, in the
/// motor's configured encoder units (V5 default: degrees).
/// Implementations MUST return cumulative readings (tare() sets zero).
class ISideEncoder {
public:
    virtual ~ISideEncoder() = default;
    /// Cumulative shaft angle since last tare(), in degrees.
    virtual double positionDeg() = 0;
    /// Measured shaft speed, RPM (motor shaft, before external gearing).
    virtual double shaftRpm() = 0;
    /// Power Health: false if the brain reports this side unplugged/error.
    virtual bool healthy() = 0;
    /// Zero the cumulative reading (idempotent).
    virtual void tare() = 0;
};

/// Optional gyroscope seam (PROS IMU adapter). All angles CCW-positive deg.
class IGyro {
public:
    virtual ~IGyro() = default;
    /// True while the sensor reports usable data.
    virtual bool healthy() = 0;
    /// Degrees rotated since last consumeDelta() call (CCW+). Consumes.
    virtual double consumeDeltaDeg() = 0;
    /// Begin calibration (blocking duration hint, seconds).
    virtual void startCalibrate(int seconds) = 0;
    /// True when the previous startCalibrate finished.
    virtual bool calibrateDone() = 0;
    /// Fixed heading offset applied at tare (degrees).
    virtual void setYawOffset(double deg) = 0;
};

/// Drive-power seam: [-100..100] percentages per side.
class IDrivePower {
public:
    virtual ~IDrivePower() = default;
    virtual void drive(double leftPct, double rightPct) = 0;
    virtual void brakeHold() = 0;
    virtual void brakeCoast() = 0;
};

} // namespace velolib
