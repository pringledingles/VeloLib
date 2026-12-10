// VeloLib — PROS adapters (compiled only when building inside a PROS project
// with VELOLIB_PROS defined, e.g. via the library template target flags).
#include "velolib/pros_adapters.hpp"

#if defined(VELOLIB_PROS)

namespace velolib {

ProsSideEncoder::ProsSideEncoder(pros::MotorGroup& mg) : mg_(mg) {}

double ProsSideEncoder::positionDeg() {
    // MotorGroup position: degrees at motor shaft when using default
    // DEGREE encoder units. Sum the group average cumulatively? PROS returns
    // per-motor values; averaging after tare preserves sign conventions.
    const double v = mg_.get_position();
    return std::isfinite(v) ? v : lastHealthy_;
}

double ProsSideEncoder::shaftRpm() {
    const double v = mg_.get_actual_velocity();
    return std::isfinite(v) ? v : 0.0;
}

bool ProsSideEncoder::healthy() {
    return mg_.get_efficiency() >= 0 && mg_.is_installed();
}

void ProsSideEncoder::tare() { mg_.tare_position(); lastHealthy_ = 0; }

ProsGyro::ProsGyro(pros::Imu& imu, int calibrateSeconds)
    : imu_(imu), calibrateSeconds_(calibrateSeconds) {}

bool ProsGyro::healthy() {
    const auto st = imu_.get_status();
    return !(st & pros::c::E_IMU_STATUS_ERROR) &&
           (st & pros::c::E_IMU_STATUS_CALIBRATED);
}

double ProsGyro::consumeDeltaDeg() {
    const double yaw = imu_.get_yaw();
    if (!std::isfinite(yaw)) return 0.0;
    // get_yaw is continuous (wraps handled by PROS aggregation); delta:
    const double d = yaw - lastYaw_;
    lastYaw_ = yaw;
    return d - offset_;  // offset folds drift-removal; refined in calibrate()
}

void ProsGyro::startCalibrate(int seconds) {
    calibrateSeconds_ = seconds;
    imu_.reset(true);
}

bool ProsGyro::calibrateDone() {
    return imu_.is_calibrating() == false;
}

void ProsGyro::setYawOffset(double deg) { offset_ = deg; }

ProsPower::ProsPower(pros::MotorGroup& l, pros::MotorGroup& r)
    : left_(l), right_(r) {}

void ProsPower::drive(double leftPct, double rightPct) {
    // Voltage approximates percent; 12000 mV ceiling.
    left_.move_voltage(static_cast<int32_t>(leftPct * 120.0));
    right_.move_voltage(static_cast<int32_t>(rightPct * 120.0));
}

void ProsPower::brakeHold() { left_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                              right_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                              left_.brake(); right_.brake(); }

void ProsPower::brakeCoast() { left_.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
                               right_.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
                               left_.brake(); right_.brake(); }

} // namespace velolib
#endif // VELOLIB_PROS
