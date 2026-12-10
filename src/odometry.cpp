// VeloLib — odometry.cpp — midpoint-arc differential odometry.
#include "velolib/odometry.hpp"

namespace velolib {

void Odometry::setPose(const Pose& p) {
    std::scoped_lock lk(m_);
    pose_ = p;
    pose_.theta = normalizeAngle(pose_.theta);
    twist_ = {};
}

Pose Odometry::getPose() const {
    std::scoped_lock lk(m_);
    return pose_;
}

Twist Odometry::getTwist() const {
    std::scoped_lock lk(m_);
    return twist_;
}

void Odometry::update(const WheelDelta& s, double gyroWeight) {
    // Convert wheel arcs (already slipped if configured).
    double dl = s.left, dr = s.right;
    const double dt = (s.dt > 1e-4 && s.dt < 0.5) ? s.dt : 0.010;

    // Non-finite guard: a disconnected/erroneous sensor must not poison pose.
    if (!std::isfinite(dl) || !std::isfinite(dr)) return;

    // Encoder-implied heading change (radians).
    const DrivetrainGeometry g = scaler_.geometry();
    double dThetaEnc = (dr - dl) / g.trackWidth;              // rad
    double dTheta = dThetaEnc;

    // Optional IMU fusion: weight the gyro by agreement & magnitude.
    if (s.hasGyroDelta && std::isfinite(s.gyroDeltaDeg)) {
        const double dThetaImu = degToRad(s.gyroDeltaDeg);
        const double w = clampd(gyroWeight, 0.0, 1.0);
        // When |gyro| ≫ |enc| the encoders are slipping — favor gyro harder.
        double wDyn = w;
        const double magI = std::fabs(dThetaImu), magE = std::fabs(dThetaEnc);
        if (magI > 1e-6 && magE > 1e-6) {
            const double ratio = magE / (magE + magI);
            wDyn = clampd(w + (1.0 - w) * (1.0 - ratio), 0.0, 1.0);
        }
        dTheta = wDyn * dThetaImu + (1.0 - wDyn) * dThetaEnc;
    }

    const double ds = 0.5 * (dl + dr);   // arc length, signed
    const double thetaPrev = degToRad(pose_.theta);
    const double thetaMid = thetaPrev + 0.5 * dTheta;   // midpoint of the arc

    Pose next;
    next.x = pose_.x + ds * std::cos(thetaMid);
    next.y = pose_.y + ds * std::sin(thetaMid);
    next.theta = radToDeg(thetaPrev + dTheta);
    next.theta = normalizeAngle(next.theta);

    twist_.linearVel = ds / dt;
    twist_.angularVel = radToDeg(dTheta) / dt;
    twist_.distanceTraveled += std::fabs(ds);
    const double vmax = g.maxLinearVel * 1.5;
    twist_.linearVel = clampd(twist_.linearVel, -vmax, vmax);

    pose_ = next;
    lastT_ = static_cast<double>(time(nullptr));
}

} // namespace velolib
