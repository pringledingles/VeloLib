// VeloLib — tests/sim.hpp: synthetic motor rigs driving the SAME
// core the robot runs.
#pragma once
#include "velolib/hal.hpp"

namespace velolib::sim {

/// Ideal differential-drive plant (declaration; see sim.cpp).
class SimPlant {
public:
    double trackWidth = 12.5;     // in
    double wheelDia = 3.25;       // in
    double gearRatio = 1.0;       // motor revs per wheel rev
    double maxWheelIpS = 40.0;    // wheel surface speed at 100% power
    double accelInS2 = 120.0;     // wheel accel cap
    double scrubGain = 0.0;       // 0..0.25 scrub coefficient

    double leftPos = 0.0, rightPos = 0.0;      // wheel arc inches
    double leftVel = 0.0, rightVel = 0.0;
    double theta = 0.0, x = 0.0, y = 0.0;      // plant truth pose

    void step(double lPct, double rPct, double dt);
};

/// Encoder seam over the plant. Adds measurement noise/faults.
class SimEncoders final : public ISideEncoder {
public:
    SimEncoders(SimPlant& p, bool isLeft) : p_(p), left_(isLeft) {}
    double positionDeg() override;
    double shaftRpm() override;
    bool healthy() override { return !broken_; }
    void tare() override { pos_ = 0; }
    void setBroken(bool b) { broken_ = b; }
    double noiseDeg = 0.0;
    unsigned seed = 12345;
    double lastSample() const { return prev_; }   // test helper
private:
    SimPlant& p_; bool left_;
    double pos_ = 0.0, prev_ = 0.0;
    bool broken_ = false;
};

/// Power seam recording last command (tests inspect it).
class SimPower final : public IDrivePower {
public:
    void drive(double l, double r) override { l_ = l; r_ = r; }
    void brakeHold() override { l_ = r_ = 0; }
    void brakeCoast() override { l_ = r_ = 0; }
    double lastLeft() const { return l_; }
    double lastRight() const { return r_; }
private:
    double l_ = 0, r_ = 0;
};

} // namespace velolib::sim
