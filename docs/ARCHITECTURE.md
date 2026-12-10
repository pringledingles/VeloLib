# VeloLib — Architecture & Feasibility

Status: **v0.1.0-alpha design** · Target: VEX V5 · PROS kernel 4.x · C++20

## 1. What VeloLib is

VeloLib is a motion-control and localization library for VEX V5 robots that
gets its position estimate from the **drivetrain's own smart-motor encoders**.
No dedicated tracking wheels. No external rotation sensors. An IMU improves
heading when present; the library is fully functional without one.

It is inspired by LemLib's developer experience (coordinate-based autonomous,
Params structs, `calibrate(); setPose(); moveToPoint();`) but is an independent
implementation with a different architecture: a **pure-C++ kinematic core that
runs and is unit-tested on any computer**, with thin hardware adapters toward
PROS.

## 2. Relationship to LemLib (honest comparison)

| Aspect | LemLib | VeloLib |
|---|---|---|
| Primary odometry source | powered-drivetrain motors **or** unpowered tracking wheels; docs & tuning culture assume tracking wheels | drivetrain motor encoders by design; tracking-wheel-free |
| Core testability | hardware-targeted | kinematic core is pure C++, unit-tested off-robot |
| Odometry model | per-axis approximation ("position formula" style, cos/sin blending) | **exact midpoint-arc integration** per update |
| Heading sources | motor difference or IMU | motor difference, optional IMU fusion (dynamic-weight complementary filter), slip factor per side |
| Distribution | depot + prebuilt binary | depot + source package (PROS builds from source) |

LemLib's motor-based odometry already exists — VeloLib's contribution is not
"inventing motor odometry" but an independent, arc-exact, simulation-tested
implementation with calibration calculators and a HAL that keeps the brain
off the robot.

## 3. Coordinate convention

- Units: **inches, degrees** in the public API.
- Right-handed field frame: **+X toward the opposing alliance wall**,
  **+Y toward the wall next to the driver station ladder**, theta increasing
  **counter-clockwise** (compass-of-the-field style: 0° = facing +X, 90° = +Y),
  measured CW-positive? — **Decision: theta is CCW-positive**, matching the
  right-handed frame and `atan2(y, x)` directly, and matching LemLib's
  convention (they use CW-positive on the field with 0 east; VeloLib keeps
  atan2-consistency instead).
- Robot frame: +X forward, +Y left.
- Pose: `(x, y, theta)` with theta normalized to (-180, 180].

## 4. Kinematics & odometry math

Per update (10 ms), for each side:

```
ticksDelta      = motor.getPositionDelta()          // degrees at motor shaft
wheelDelta_in   = ticksDelta / 360 * gearRatio * π * wheelDiameter
```

gearing here is the **external gear reduction** motor→wheel (wheel turns per
motor turn = 1/gearRatio... we adopt *gearRatio = motor revs per wheel rev*,
i.e., a 36:1 external reduction is 36 — same as LemLib's TrackingWheel
convention).

Differential unicycle with the **midpoint arc** (exact for constant-curvature
segments — every update integrates along the arc actually traversed, instead
of treating motion as straight lines):

```
d_s  = (Δr + Δl) / 2                     // signed arc length, inches
dθ   = (Δr − Δl) / trackWidth            // radians, CCW-positive
θ'   = normalize(θ + dθ)
dx   = d_s · cos(θ + dθ/2)               // chord evaluated at arc midpoint
dy   = d_s · sin(θ + dθ/2)
x'   = x + dx ; y' = y + dy
```

In-place turns (d_s≈0), straights (dθ≈0) and reverses fall out naturally.
Velocities: linear = d_s/dt, angular = dθ/dt, computed from consecutive poses.

### Slip compensation (optional, explicit, bounded)
Omni/mecanum wheels scrub; motor encoders over-report travel during
acceleration bursts and pushes. VeloLib offers *calibrated scalar trims*
`slipFactorL/R ∈ (0.8…1.0]` applied to wheel deltas, and — when an IMU is
present — uses IMU Δθ to retro-correct the *implied* track width ratio
rather than trust encoder curvature blindly.

### IMU fusion (optional)
When available: `θ = w·θ_imu + (1−w)·θ_enc` with
`w = clamp(|Δθ_imu| / (|Δθ_imu| + k), w_min, w_max)` — trusts the gyro during
motion, blends back toward encoder difference when the gyro is saturated or
disconnected. All weights exposed and documented; fusion degrades gracefully
(the encoder path is always the fallback). No Kalman filter in v0.1: justified
by tuning burden for students; complementary filtering achieves most of the
benefit with two constants instead of six covariances.

## 5. Accuracy expectations — stated plainly

- **Encoder-only mode**: reasonable straight-line distance (±0.5–2 in per 96+
  inch field run *with calibrated wheel diameter*), heading drift that grows
  with aggressive turns (scrub), position error compounding with drift.
- It **cannot** compete with perpendicular tracking wheels for horizontal
  slip during defensive play.
- Mass/CG inputs inform the *optional* accel/velocity feed-forward model only;
  they are **not** part of the position solution. Physical specs alone never
  determine position.
- All accuracy statements are engineering expectations; **numbers on a
  scoreboard require a robot** (v0.1 has zero physical validation — labeled).

## 6. Architecture

```
      ┌───────────────────── src/tests (host) ────────────────────┐
      │ FakeEncoderPair drives the SAME core the robot will run   │
      └──────────────────────────┬────────────────────────────────┘
                                 │ EncoderSample {dl, dr, dt}
                        v110lib::Odometry  (pure)
                        v110lib::PID      (pure)
                        v110lib::ExitCondition (pure)
                                 │ consumes/produces plain units
                     ┌───────────┴───────────┐
              pros_adapters.cpp      Chassis (task orchestration)
        (pros::MotorGroup/IMU)       motions, async handle, cancellation
```

- **Pure core** (`Odometry`, `PID`, angle math, kinematics converters) has no
  PROS include → compiles on host, tested exhaustively.
- **Adapters** translate PROS API → `IEncoderSource`/`IGyro` (few lines each).
- **Chassis** owns a PROS `Task` at 10 ms; motions are states of one task
  (no per-motion tasks → no competition-callback interference); all motions
  return a `MotionHandle` (`isSettled()`, `cancel()`, `wait()`).
- Blocking aliases (`async=false`) exist but competition callbacks should use
  the async default.

## 7. Calibration model

| Parameter | Procedure VeloLib automates/calculates |
|---|---|
| wheel diameter | drive a known tape-measure distance D; newDia = dia · (reported / D) — inverted trim |
| track width | rotate in place N net turns; newTW = TW · (ΣencoderΔθ / ΣimuΔθ) using whichever sensor is trusted; with IMU: TW' = TW · (IMUΔθ_sum / encΔθ_sum) |
| gearing | not auto-measurable — user enters cartridge RPM + driven teeth ratio; sanity-checked against free-spin velocity |
| left/right trim | swap-error detector + per-side slip scalars from symmetric-vs-asymmetric test runs |
| IMU offset | recorded during calibrate(); auto-applied |
| slip factors | iterative: compare predicted vs IMU-integrated displacement arcs, converge scalar (0.98 typical) |

Each routine returns *both* the suggested value and the raw measurement so
teams can sanity-check the math on paper.

## 8. Feasibility & risks

- PROS toolchain on this machine: attempted via `pros-cli` (pip). Kernel
  headers download needs network+device registration only at upload; **compilation**
  needs the CLI + kernel. Fallback: library ships as source; PROS build
  verified if CLI works, otherwise flagged "PROS-compile unverified" in v0.1.0-alpha.
-Encoder quantization: V5 gives 0.1°(*) effective resolution; at 3.25″ wheel,
  1 tick ≈ 0.00028″ — negligible vs mechanical compliance.
- Hub-only encoders see *wheel slippage and sag* — mitigated by §5 honesty +
  slip trims, eliminated only by tracking wheels (roadmapped as opt-in, v0.2).

(*) deg-encoder-units default; docs state how to verify on a given brain.
