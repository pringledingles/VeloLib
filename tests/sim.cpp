// VeloLib — tests/sim.cpp — the synthetic plant. Physics is intentionally
// simple (first-order drive dynamics + scrub term) but *real enough* to
// exercise the odometry math, slip handling, timeouts, and fault paths.
#include "sim.hpp"
#include "velolib/types.hpp"
#include <random>

namespace velolib::sim {

void SimPlant::step(double lPct, double rPct, double dt) {
    const double tgtL = lPct / 100.0 * maxWheelIpS;
    const double tgtR = rPct / 100.0 * maxWheelIpS;
    const double maxStep = accelInS2 * dt;
    leftVel  += clampd(tgtL - leftVel,  -maxStep, maxStep);
    rightVel += clampd(tgtR - rightVel, -maxStep, maxStep);
    const double dL = leftVel * dt, dR = rightVel * dt;
    leftPos += dL; rightPos += dR;
    // Truth kinematics with midpoint arc (mirrors the core so slip models,
    // not integration scheme, dominate residual comparisons).
    const double dTh = (dR - dL) / trackWidth;
    const double ds  = 0.5 * (dL + dR) * (1.0 - scrubGain * std::fabs(rPct - lPct) / 200.0);
    const double mid = theta + 0.5 * dTh;
    x += ds * std::cos(mid); y += ds * std::sin(mid);
    theta += dTh;
}

double SimEncoders::positionDeg() {
    if (broken_) return NAN;
    // motor revs = wheel revs * gearRatio ; degrees likewise
    const double wheelIn = left_ ? p_.leftPos : p_.rightPos;
    const double wheelRev = wheelIn / (kPi * p_.wheelDia);
    const double motorDeg = wheelRev * p_.gearRatio * 360.0;
    // cheap deterministic noise
    seed = seed * 1664525u + 1013904223u;
    const double n = noiseDeg * (((seed >> 16) % 2001 - 1000) / 1000.0);
    pos_ = motorDeg + n;
    return pos_;
}

double SimEncoders::shaftRpm() {
    const double ips = left_ ? p_.leftVel : p_.rightVel;
    return ips / (kPi * p_.wheelDia) * p_.gearRatio * 60.0;
}

} // namespace velolib::sim
