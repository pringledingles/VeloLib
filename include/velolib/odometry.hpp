// VeloLib — odometry.hpp
// Differential-drivetrain odometry from drivetrain motor encoders.
//
// PURE CORE: no PROS includes. Hardware adapters feed wheel deltas in inches;
// tests feed synthetic deltas. Midpoint-arc integration (see ARCHITECTURE.md §4).
#pragma once
#include "velolib/types.hpp"
#include <cstdint>

// Threading shim: real std::mutex where <mutex> exists (host builds); a
// no-op lock on FREERTOS/PROS arm toolchains whose libc++ omits it (the
// odometry is driven from exactly one task, so exclusion is unnecessary).
#if defined(VELOLIB_PROS) || defined(VELOLIB_FREERTOS) || \
    !defined(__has_include) || !__has_include(<mutex>)
#define VELOLIB_NO_STD_MUTEX 1
#endif

#if defined(VELOLIB_NO_STD_MUTEX)
namespace velolib {
struct NullMutex { void lock(){} void unlock(){} };
template<class M> class BasicGuard {
 public: explicit BasicGuard(M& m){ (void)m; }  // RAII no-op
};
using Mutex = NullMutex;
template<class M> using Lock = BasicGuard<M>;
} // namespace velolib
#else
#include <mutex>
namespace velolib {
using Mutex = std::mutex;
template<class M> using Lock = std::scoped_lock<M>;
} // namespace velolib
#endif
#define VELOLIB_LOCK(m) velolib::Lock<decltype(m)> lk(m)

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
        VELOLIB_LOCK(m_);
        scaler_.setGeometry(geom);
    }
    DrivetrainGeometry geometry() const {
        VELOLIB_LOCK(m_);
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
    mutable Mutex m_;
    EncoderScaler scaler_;
    Pose pose_{};
    Twist twist_{};
    double lastT_ = 0.0;
};

} // namespace velolib
