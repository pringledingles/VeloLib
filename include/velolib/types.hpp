// VeloLib — types.hpp
// Fundamental types, units and angle utilities for the public API.
// Units: inches (length), degrees (angle), seconds (time), RPM (velocity).
#pragma once
#include <cmath>

namespace velolib {

constexpr double kPi = 3.14159265358979323846;

/// Field/robot pose. theta in degrees, normalized to (-180, 180].
struct Pose {
    double x = 0.0;      ///< inches, field frame
    double y = 0.0;      ///< inches, field frame
    double theta = 0.0;  ///< degrees, CCW-positive, (-180, 180]

    Pose() = default;
    Pose(double ix, double iy, double itheta) : x(ix), y(iy), theta(itheta) {}

    double distTo(const Pose& o) const {
        const double dx = x - o.x, dy = y - o.y;
        return std::sqrt(dx * dx + dy * dy);
    }
};

/// Signed shortest angular error a→b, degrees, in (-180, 180].
inline double angleError(double target, double current) {
    double e = std::fmod(target - current, 360.0);
    if (e > 180.0)  e -= 360.0;
    if (e <= -180.0) e += 360.0;
    return e;
}

/// Normalize angle to (-180, 180].
inline double normalizeAngle(double deg) {
    double a = std::fmod(deg + 180.0, 360.0);
    if (a < 0) a += 360.0;
    return a - 180.0;
}

inline double degToRad(double deg) { return deg * kPi / 180.0; }
inline double radToDeg(double rad) { return rad * 180.0 / kPi; }

/// Clamp helper used across controllers.
inline double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/// Robot-motion telemetry snapshot produced by the odometry task.
struct Twist {
    double linearVel = 0.0;    ///< in/s, signed (negative = reversing)
    double angularVel = 0.0;   ///< deg/s, CCW-positive
    double distanceTraveled = 0.0; ///< in, arc length since reset (unsigned)
    double linearAccel = 0.0;  ///< in/s^2, best-effort estimate
};

/// Which physical side a controller command refers to.
enum class DriveSide { LEFT, RIGHT };

/// Direction constraint for turns; Auto picks the shorter path.
enum class AngularDirection {
    AUTO, CW_CLOCKWISE, CCW_COUNTERCLOCKWISE
};

} // namespace velolib
