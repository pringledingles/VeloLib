// VeloLib — chassis.cpp
// Orchestration + the pure control-law implementations.
#include "velolib/chassis.hpp"
#include <cstdio>

#if defined(VELOLIB_PROS)
#include "pros/rtos.hpp"
#endif

namespace velolib {

namespace {
constexpr int kTaskPeriodMs = 10;

double pctCap(double v, double capPct) {
    return clampd(v, -capPct, capPct);
}
} // namespace

Chassis::Chassis(ISideEncoder& left, ISideEncoder& right, IDrivePower& power,
                 const DrivetrainGeometry& geom, IGyro* gyro)
    : left_(&left), right_(&right), power_(&power), gyro_(gyro),
      geom_(geom), scaler_(geom), odom_(geom),
      latPid_(ctrl_.lateral), angPid_(ctrl_.angular),
      exitLat_(ctrl_.settleDistIn, ctrl_.settleCount),
      exitAng_(ctrl_.settleHeadDeg, ctrl_.settleCount) {}

bool Chassis::calibrate(bool calibrateImu) {
    bool ok = true;
    if (!EncoderScaler::valid(geom_)) {
        std::fprintf(stderr,
            "[velolib] invalid geometry (tw=%.2f dia=%.2f ratio=%.2f)\n",
            geom_.trackWidth, geom_.wheelDiameter, geom_.gearRatio);
        ok = false;
    }
    if (!left_->healthy() || !right_->healthy()) {
        std::fprintf(stderr,
            "[velolib] drivetrain side unhealthy — refusing calibrate\n");
        ok = false;
    }
    left_->tare(); right_->tare();
    odom_.setGeometry(geom_);
    odom_.setPose(Pose{});
    if (gyro_ && calibrateImu) {
        gyro_->startCalibrate(2);
        // Short bounded wait; never stall competition initialization forever.
        for (int waited = 0; waited < 3000; waited += 20) {
            if (gyro_->calibrateDone()) break;
#if defined(VELOLIB_PROS)
            pros::delay(20);
#else
            struct timespec ts{0, 20 * 1000 * 1000};
            nanosleep(&ts, nullptr);
#endif
        }
        if (!gyro_->calibrateDone()) {
            std::fprintf(stderr,
                "[velolib] IMU calibration timeout — continuing encoder-only\n");
        }
    }
    if (ok) std::fprintf(stdout, "[velolib] chassis calibrated\n");
    return ok;
}

void Chassis::setPose(const Pose& p) {
    Pose q = p;
    q.theta = normalizeAngle(q.theta);
    odom_.setPose(q);
}

Pose Chassis::getPose() const { return odom_.getPose(); }
Twist Chassis::getTwist() const { return odom_.getTwist(); }

// ---------------------------------------------------------------------------
// Pure control-law math
// ---------------------------------------------------------------------------
std::pair<double,double> Chassis::tankFromErrors(
        double lateralErrIn, double angErrDeg,
        const ControllerSettings& cs, PidGains latG, PidGains angG,
        double dt) {
    // static PIDs here would smear state across motions; Chassis keeps the
    // real ones — this free function exists for unit tests & transparency.
    PID lat(latG), ang(angG);
    double fwd = lat.step(lateralErrIn, dt);
    double turn = ang.step(angleError(0.0, angErrDeg), dt);
    fwd = pctCap(fwd, cs.lateralMaxPct);
    turn = pctCap(turn, cs.angularMaxPct);
    return { clampd(fwd - turn, -100, 100),
             clampd(fwd + turn, -100, 100) };
}

Pose Chassis::carrotFor(const Pose& pose, const Pose& target,
                        const MotionParams& mp) {
    // Extend the target backwards along its heading to curve the approach:
    // carrot = target - lead * dist * unit(target.heading) when driving
    // forwards; mirrored when reversing. Pure geometry, documented in §4.
    const double lead = clampd(mp.lead, 0.0, 1.5);
    const double dirSign = mp.forwards ? -1.0 : 1.0;
    const double th = degToRad(target.theta);
    const double d = pose.distTo(target);
    Pose carrot = target;
    carrot.x += dirSign * lead * d * std::cos(th);
    carrot.y += dirSign * lead * d * std::sin(th);
    return carrot;
}

void MotionHandle::wait() const {
    for (;;) {
        auto d = doneFlag.lock();
        auto c = cancelFlag.lock();
        if ((d && d->load()) || (c && c->load())) return;
#if defined(VELOLIB_PROS)
        pros::delay(10);
#else
        struct timespec ts{0, 10 * 1000 * 1000};
        nanosleep(&ts, nullptr);
#endif
    }
}

// ---------------------------------------------------------------------------
// Motion state machine (hardware-orbiting; single task model)
// ---------------------------------------------------------------------------
void Chassis::ensureTask() {
#if defined(VELOLIB_PROS)
    if (!running_.exchange(true)) {
        task_ = new pros::Task([this] { taskLoop(); }, TASK_PRIORITY_DEFAULT - 1);
    }
#endif
}

void Chassis::stepInto(Kind k, const Pose& t, double heading,
                       const MotionParams& p, int timeoutMs) {
    kind_ = k; target_ = t; targetHeadingDeg_ = normalizeAngle(heading);
    mp_ = p;
    deadline_ = std::chrono::steady_clock::now() +
                std::chrono::milliseconds(timeoutMs);
    cancel_ = std::make_shared<std::atomic_bool>(false);
    done_ = std::make_shared<std::atomic_bool>(false);
    latPid_.reset(); angPid_.reset();
    exitLat_.reset(); exitAng_.reset();
    ensureTask();
}

MotionHandle Chassis::moveToPoint(double x, double y, int timeoutMs,
                                  const MotionParams& p) {
    stepInto(Kind::POINT, Pose{x, y, getPose().theta}, 0, p, timeoutMs);
    return {cancel_, done_};
}

MotionHandle Chassis::turnToHeading(double thetaDeg, int timeoutMs,
                                    const MotionParams& p) {
    stepInto(Kind::HEADING, getPose(), thetaDeg, p, timeoutMs);
    return {cancel_, done_};
}

MotionHandle Chassis::turnToPoint(double x, double y, int timeoutMs,
                                  const MotionParams& p) {
    Pose cur = getPose();
    const double tgt = radToDeg(std::atan2(y - cur.y, x - cur.x));
    const double facing = p.forwards ? tgt : normalizeAngle(tgt + 180.0);
    stepInto(Kind::POINT_FACE, cur, facing, p, timeoutMs);
    return {cancel_, done_};
}

/** One controller tick. Returns true when motion finished. */
bool Chassis::stepMotion(int dtMs) {
    if (kind_ == Kind::NONE) return true;
    if (cancel_->load()) { setDrive(0, 0); done_->store(true); return true; }
    if (std::chrono::steady_clock::now() > deadline_) {
        setDrive(0, 0); done_->store(true);
        std::fprintf(stderr, "[velolib] motion timeout\n");
        return true;
    }
    const double dt = dtMs / 1000.0;
    const Pose pose = getPose();

    if (kind_ == Kind::HEADING || kind_ == Kind::POINT_FACE) {
        double err = angleError(targetHeadingDeg_, pose.theta);
        // Directional constraint
        if (mp_.direction == AngularDirection::CW_CLOCKWISE && err > 0)
            err -= 360.0;
        if (mp_.direction == AngularDirection::CCW_COUNTERCLOCKWISE && err < 0)
            err += 360.0;
        double out = angPid_.step(err, dt);
        out = pctCap(out, std::min(ctrl_.angularMaxPct, mp_.maxSpeedPct));
        if (mp_.minSpeedPct > 0 && std::fabs(err) > mp_.earlyExitRangeDeg)
            out = out >= 0 ? std::max(out, mp_.minSpeedPct)
                           : std::min(out, -mp_.minSpeedPct);
        setDrive(-out, out);
        const double band = mp_.earlyExitRangeDeg > 0 ?
                            mp_.earlyExitRangeDeg : ctrl_.settleHeadDeg;
        if (exitAng_.update(std::fabs(err))) {
            setDrive(0, 0); done_->store(true); return true;
        }
        return false;
    }

    // POINT: carrot-following with coupled lateral + (gentle) heading terms.
    const Pose carrot = carrotFor(pose, target_, mp_);
    const double dx = carrot.x - pose.x, dy = carrot.y - pose.y;
    const double distErr = std::hypot(target_.x - pose.x, target_.y - pose.y);
    const double thRad = degToRad(pose.theta);
    // Errors expressed in ROBOT frame (forward/left)
    const double fwdErr = dx * std::cos(thRad) + dy * std::sin(thRad);
    const double latErr = -dx * std::sin(thRad) + dy * std::cos(thRad);
    const double dirSign = mp_.forwards ? 1.0 : -1.0;

    double fwd = latPid_.step(dirSign * fwdErr, dt);
    fwd = pctCap(fwd, std::min(ctrl_.lateralMaxPct, mp_.maxSpeedPct));
    if (mp_.minSpeedPct > 0 && distErr > 3.0 * ctrl_.settleDistIn)
        fwd = fwd >= 0 ? std::max(fwd, mp_.minSpeedPct)
                       : std::min(fwd, -mp_.minSpeedPct);

    // Aim at the carrot for curvature; final settle aims at target.
    const double aimX = distErr > 4.0 ? carrot.x : target_.x;
    const double aimY = distErr > 4.0 ? carrot.y : target_.y;
    const double bearing = radToDeg(std::atan2(aimY - pose.y, aimX - pose.x));
    double headErr = angleError(bearing, pose.theta);
    if (!mp_.forwards) headErr = angleError(normalizeAngle(bearing + 180), pose.theta);
    double turn = angPid_.step(headErr, dt) *
                  (distErr > 4.0 ? 1.0 : 0.4);  // softer heading kick on settle
    turn = pctCap(turn, ctrl_.angularMaxPct);

    setDrive(clampd(dirSign * fwd - turn, -100, 100),
             clampd(dirSign * fwd + turn, -100, 100));

    const double band = mp_.earlyExitRangeIn > 0 ?
                        mp_.earlyExitRangeIn : ctrl_.settleDistIn;
    if (exitLat_.update(distErr)) {
        setDrive(0, 0); done_->store(true); return true;
    }
    return false;
}

void Chassis::setDrive(double lPct, double rPct) { power_->drive(lPct, rPct); }

void Chassis::tank(int leftPct, int rightPct) {
    kind_ = Kind::NONE;
    setDrive(clampd(leftPct, -100.0, 100.0), clampd(rightPct, -100.0, 100.0));
}

void Chassis::arcade(int throttlePct, int turnPct) {
    tank(clampd(throttlePct + turnPct, -100, 100),
         clampd(throttlePct - turnPct, -100, 100));
}

void Chassis::setBrakeMode(bool hold) {
    if (hold) power_->brakeHold(); else power_->brakeCoast();
}

void Chassis::cancelAll() {
    if (cancel_) cancel_->store(true);
    kind_ = Kind::NONE;
    setDrive(0, 0);
}

#if defined(VELOLIB_PROS)
void Chassis::taskLoop() {
    uint32_t prevWake = pros::millis();
    for (;;) {
        stepMotion(kTaskPeriodMs);
        // Integrated encoder sampling — the robot's true measurement path.
        const double dt = kTaskPeriodMs / 1000.0;
        static thread_local double lastL = 0, lastR = 0;
        const double lDeg = left_->positionDeg();
        const double rDeg = right_->positionDeg();
        WheelDelta s;
        s.left = scaler_.motorDegToInches(lDeg - lastL, /*isLeft*/ true);
        s.right = scaler_.motorDegToInches(rDeg - lastR, false);
        if (gyro_ && gyro_->healthy()) {
            s.hasGyroDelta = true;
            s.gyroDeltaDeg = gyro_->consumeDeltaDeg();
        }
        lastL = lDeg; lastR = rDeg;
        odom_.update(s);
        prevWake += kTaskPeriodMs;
        pros::Task::delay_until(&prevWake, kTaskPeriodMs);
    }
}
#endif

} // namespace velolib
