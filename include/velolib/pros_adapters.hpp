// VeloLib — pros_adapters.hpp
#pragma once
#include "velolib/hal.hpp"

#if defined(VELOLIB_PROS)
#include <cmath>
#include "main.h"   // PROS project entry header (brings pros/*.hh)

namespace velolib {

class ProsSideEncoder final : public ISideEncoder {
public:
    explicit ProsSideEncoder(pros::MotorGroup& mg);
    double positionDeg() override;
    double shaftRpm() override;
    bool healthy() override;
    void tare() override;
private:
    pros::MotorGroup& mg_;
    double lastHealthy_ = 0.0;
};

class ProsGyro final : public IGyro {
public:
    explicit ProsGyro(pros::Imu& imu, int calibrateSeconds = 2);
    bool healthy() override;
    double consumeDeltaDeg() override;
    void startCalibrate(int seconds) override;
    bool calibrateDone() override;
    void setYawOffset(double deg) override;
private:
    pros::Imu& imu_;
    int calibrateSeconds_;
    double lastYaw_ = 0.0;
    double offset_ = 0.0;
};

class ProsPower final : public IDrivePower {
public:
    ProsPower(pros::MotorGroup& left, pros::MotorGroup& right);
    void drive(double leftPct, double rightPct) override;
    void brakeHold() override;
    void brakeCoast() override;
private:
    pros::MotorGroup& left_;
    pros::MotorGroup& right_;
};

} // namespace velolib
#endif // guard
