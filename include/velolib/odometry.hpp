// VeloLib — odometry.hpp
// Differential-drivetrain odometry from drivetrain motor encoders.
//
// PURE CORE: no PROS includes. Hardware adapters feed wheel deltas in inches;
// tests feed synthetic deltas. Midpoint-arc integration (see ARCHITECTURE.md §4).
#pragma once
#include "velolib/types.hpp"
#include <cstdint>
#include <mutex>

// Threading shim: real std::mutex on host builds; a no-op lock on
// FREERTOS/PROS where the odometry is driven from exactly one task. Keeps
// <pthread> out of the arm toolchain until multi-threaded consumers exist.
#if defined(VELOLIB_FREERTOS)
namespace velolib { class NullMutex { public: void lock(){} void unlock(){} }; }
namespace std { template<> class lock_guard<velolib::NullMutex> {
 public: explicit lock_guard(velolib::NullMutex&) {} }; }
#endif
#if !defined(VELOLIB_FREERTOS)
#define VELOLIB_MUTEX std::mutex
#else
#define VELOLIB_MUTEX velolib::NullMutex
#endif

namespace velolib {

/// Physical/kinematic parameters of the differential drivetrain.
/// Units: inches & degrees. gearRatio = MOTOR revs per WHEEL rev (36 = 36:1
/// reduction motor->wheel). slipFactors: calibrated scalars in (0.8, 1.0];
/// 1.0 disables trimming.
struct DrivetrainGeometry {
    double trackWidth = 10.0;      ///< left-right wheel contact separation
    double wheelDiameter = 2.75;   ///< driven wheel OD
    double gearRatio = 1.0;        ///< motor revs per wheel rev
    double slipFactorLeft = 1.0;   ///< 1.0 = trust encoder fully
    double slipFactorRight = 1.0;
    double maxLinearVel = 60.0;    ///< in/s, for sanity clamp on twist
};

/// One differential sample. Adapter converts motor degrees -> wheel inches:
///   inches = deltaDeg/360 / gearRatio * PI * wheelDiameter
struct WheelDelta {
    double left = 0.0;   ///< left wheel arc since previous sample, inches
    double right = 0.0;  ///< right wheel arc, inches
    double dt = 0.010;   ///< seconds between samples
    bool hasGyroDelta = false;
    double gyroDeltaDeg = 0.0; ///< IMU heading change CCW+, if available
};

/// Raw motor-telemetry → wheel-arc converter. Pure math, unit-tested.
class EncoderScaler {
public:
    EncoderScaler() = default;
    explicit EncoderScaler(const DrivetrainGeometry& g) : g_(g) {}

    void setGeometry(const DrivetrainGeometry& g) { g_ = g; }
    const DrivetrainGeometry& geometry() const { return g_; }

    /** Convert a motor-shaft degree delta (cumulative position difference)
     * to driven-wheel arc length in inches, applying the side slip trim. */
    double motorDegToInches(double deltaDeg, bool isLeft) const {
        const double wheelRev = (deltaDeg / 360.0) / g_.gearRatio;
        const double slip = isLeft ? g_.slipFactorLeft : g_.slipFactorRight;
        return wheelRev * kPi * g_.wheelDiameter * slip;
    }

    /// Sanity validator for geometry coming from users/config files.
    static bool valid(const DrivetrainGeometry& g) {
        return g.trackWidth > 1.0 && g.trackWidth < 60.0 &&
               g.wheelDiameter > 0.5 && g.wheelDiameter < 20.0 &&
               g.gearRatio > 0.01 && g.gearRatio < 200.0 &&
               g.slipFactorLeft > 0.5 && g.slipFactorLeft <= 1.2 &&
               g.slipFactorRight > 0.5 && g.slipFactorRight <= 1.2;
    }

private:
    DrivetrainGeometry g_;
};

/// Midpoint-arc odometry. Thread-safe against the update task.
class Odometry {
public:
    explicit Odometry(const DrivetrainGeometry& geom = {}) : scaler_(geom) {}

    void setGeometry(const DrivetrainGeometry& geom) {
        std::scoped_lock lk(m_);
        scaler_.setGeometry(geom);
    }
    DrivetrainGeometry geometry() const {
        std::scoped_lock lk(m_);
        return scaler_.geometry();
    }

    /// Reset pose and accumulated distance. theta in degrees.
    void setPose(const Pose& p);

    Pose getPose() const;          ///< thread-safe
    Twist getTwist() const;        ///< velocities & odometer

    /**
     * Integrate one differential sample (midpoint-arc, ARCHITECTURE §4).
     * If sample.hasGyroDelta, the IMU delta is fused into dθ with weight
     * gyroWeight (0..1); else pure encoder difference is used.
     */
    void update(const WheelDelta& sample, double gyroWeight = 0.6);

    /// Epoch of last update (monotonic seconds) — diagnostics/tests.
    double lastUpdateMonotonic() const { return lastT_; }

private:
    mutable VELOLIB_MUTEX m_;
    EncoderScaler scaler_;
    Pose pose_{};
    Twist twist_{};
    double lastT_ = 0.0;
};

} // namespace velolib
