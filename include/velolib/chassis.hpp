// VeloLib — chassis.hpp
// Public orchestration: configuration, pose store, motion primitives with
// async handles, driver helpers, cancellation, timeouts.
//
// Under PROS, one background task (10 ms) runs odometry + the active motion.
// The control-law math lives in pure functions so tests exercise exactly the
// arithmetic the robot will run.
#pragma once
#include "velolib/odometry.hpp"
#include "velolib/pid.hpp"
#include "velolib/hal.hpp"

#if defined(VELOLIB_PROS)
#include "pros/rtos.hpp"
#endif

#include <atomic>
#include <chrono>
#include <memory>
#include <utility>

namespace velolib {

/// Tuning pack for the autonomous controllers (percent outputs -100..100).
struct ControllerSettings {
    PidGains lateral{ /*kp*/ 7.0, /*ki*/ 0.0, /*kd*/ 18.0,
                      /*windup*/ 15, /*slew*/ 0 };
    PidGains angular{ /*kp*/ 2.6, /*ki*/ 0.0, /*kd*/ 12.0,
                      /*windup*/ 15, /*slew*/ 0 };
    double lateralMaxPct = 100.0;   ///< cap for translational drive
    double angularMaxPct = 100.0;   ///< cap for turn power
    double settleDistIn = 1.0;      ///< point motions: positional band
    double settleHeadDeg = 2.0;     ///< turn motions: heading band
    int settleCount = 6;            ///< consecutive in-band updates (10 ms ea)
};

/// Runtime knob pack for one motion (named-parameter emulation).
struct MotionParams {
    bool forwards = true;                 ///< reverse-facing point motions
    double maxSpeedPct = 100.0;
    double minSpeedPct = 0.0;             ///< anti-stall floor near target
    double earlyExitRangeIn = 0.0;        ///< 0 = use settleDistIn
    double earlyExitRangeDeg = 0.0;       ///< turns: 0 = settleHeadDeg
    AngularDirection direction = AngularDirection::AUTO;
    double lead = 0.6;                    ///< moveToPose carrot gain
    bool horizontalDrift = false;         ///< moveToPose: allow sliding finish
};

/// View into a running/finished motion. Safe to copy.
struct MotionHandle {
    std::weak_ptr<std::atomic_bool> cancelFlag;
    std::weak_ptr<const std::atomic_bool> doneFlag;

    void cancel() const { if (auto p = cancelFlag.lock()) p->store(true); }
    bool isCancelled() const { auto p = cancelFlag.lock(); return p && p->load(); }
    bool isSettled() const { auto p = doneFlag.lock(); return p && p->load(); }
    /// Block until settled or cancelled. Neutral under PROS (sleeps 10 ms).
    void wait() const;
};

/// differential chassis facade — the only type most users construct.
class Chassis {
public:
    Chassis(ISideEncoder& left, ISideEncoder& right, IDrivePower& power,
            const DrivetrainGeometry& geom, IGyro* gyro = nullptr);

    // ---------- lifecycle ----------
    /** Validate geometry & sensors, tare encoders, optionally calibrate the
     * IMU (blocking up to ~2 s), seed fusion weights. Call once in
     * initialize(). Returns false (and logs) when a side is unhealthy. */
    bool calibrate(bool calibrateImu = true);

    // ---------- pose ----------
    void setPose(const Pose& p);
    /// Convenience overload — setPose(x, y, thetaDegrees).
    void setPose(double x, double y, double thetaDeg) {
        setPose(Pose{x, y, thetaDeg});
    }
    Pose getPose() const;
    Twist getTwist() const;

    // ---------- motions (async default: safe in competition callbacks) ---
    MotionHandle moveToPoint(double x, double y, int timeoutMs,
                             const MotionParams& p = {});
    MotionHandle turnToHeading(double thetaDeg, int timeoutMs,
                               const MotionParams& p = {});
    MotionHandle turnToPoint(double x, double y, int timeoutMs,
                             const MotionParams& p = {});

    // ---------- driver-control helpers ----------
    void tank(int leftPct, int rightPct);          ///< direct tank drive
    void arcade(int throttlePct, int turnPct);     ///< arcade drive
    void setBrakeMode(bool hold);                  ///< hold vs coast on stop()

    // ---------- control ----------
    void cancelAll();

    // ---------- pure control-law surfaces (unit-tested) ------------------
    /// Tank voltages from pose-error pair, both PIDs. Pure function.
    static std::pair<double,double> tankFromErrors(
        double lateralErrIn, double angErrDeg,
        const ControllerSettings& cs, PidGains latG, PidGains angG, double dt);

    /// Carrot-point computation for moveToPoint (pure).
    static Pose carrotFor(const Pose& pose, const Pose& target,
                          const MotionParams& mp);

    const ControllerSettings& settings() const { return ctrl_; }
    ControllerSettings& settings() { return ctrl_; }

private:
    void ensureTask();
    void taskLoop();                      // PROS-only body
    bool stepMotion(int dtMs);            // one controller tick; pure inputs
    void setDrive(double lPct, double rPct);

    ISideEncoder* left_;
    ISideEncoder* right_;
    IDrivePower* power_;
    IGyro* gyro_;
    DrivetrainGeometry geom_;
    ControllerSettings ctrl_;

    EncoderScaler scaler_;
    Odometry odom_;

    PID latPid_, angPid_;
    ExitCondition exitLat_, exitAng_;

    // active motion descriptor
    enum class Kind { NONE, POINT, HEADING, POINT_FACE };
    void stepInto(Kind k, const Pose& t, double heading,
                  const MotionParams& p, int timeoutMs);
    Kind kind_ = Kind::NONE;
    Pose target_{};
    double targetHeadingDeg_ = 0.0;
    MotionParams mp_;
    std::chrono::steady_clock::time_point deadline_;
    std::shared_ptr<std::atomic_bool> cancel_, done_;
    double lastL_ = 0.0, lastR_ = 0.0;

    std::atomic_bool running_{false};
#if defined(VELOLIB_PROS)
    pros::Task* task_ = nullptr;
#endif
    friend class ChassisTestAccessor;
};

} // namespace velolib
