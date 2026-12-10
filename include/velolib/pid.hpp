// VeloLib — pid.hpp
// Generic PID with slew limiting, integral anti-windup and derivative-on-
// measurement. Pure C++ — unit-testable without hardware.
#pragma once
#include "velolib/types.hpp"
#include <algorithm>

namespace velolib {

/// Exit condition: settles after `count` consecutive updates with |error| < range.
class ExitCondition {
public:
    ExitCondition(double range, int count) : range_(range), count_(count) {}

    /// Feed one error sample; true once settled streak satisfied.
    bool update(double error) {
        if (std::fabs(error) <= range_) ++hit_;
        else hit_ = 0;
        return hit_ >= count_;
    }
    bool getExit() const { return hit_ >= count_; }
    void reset() { hit_ = 0; }
    void setInterval(double range, int count) { range_ = range; count_ = count; }

private:
    double range_;
    int count_;
    int hit_ = 0;
};

/// PID. Output is clamped, integral is clamped, derivative is on measurement.
struct PidGains {
    double kp = 0.0, ki = 0.0, kd = 0.0;
    double windup = 0.0;      ///< max |integral term| (actuator units)
    double slew = 0.0;        ///< max |output change| per update; 0 = off
};

class PID {
public:
    explicit PID(const PidGains& g = {}) : g_(g) {}
    void setGains(const PidGains& g) { g_ = g; }
    const PidGains& gains() const { return g_; }

    void reset() { integral_ = prevMeas_ = prevOut_ = 0; first_ = true; }

    /** Compute output toward a target of 0 (feed signed error directly).
     * dt: seconds since previous call (used only for slew rate limiting). */
    double step(double error, double dt) {
        if (first_) { prevMeas_ = error; first_ = false; }
        // derivative on measurement, wrt time — avoids setpoint-kick
        const double d = (error - prevMeas_) / (dt > 1e-6 ? dt : 1e-6);
        integral_ = std::clamp(integral_ + error * dt,
                               -g_.windup, g_.windup);
        double out = g_.kp * error + g_.ki * integral_ - g_.kd * d;
        if (g_.slew > 0) {
            const double lo = prevOut_ - g_.slew * dt;
            const double hi = prevOut_ + g_.slew * dt;
            out = clampd(out, lo, hi);
        }
        out = clampd(out, -100.0, 100.0);
        prevMeas_ = error;
        prevOut_ = out;
        return out;
    }

    double integral() const { return integral_; }

private:
    PidGains g_;
    double integral_ = 0, prevMeas_ = 0, prevOut_ = 0;
    bool first_ = true;
};

} // namespace velolib
