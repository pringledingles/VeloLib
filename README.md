# VeloLib

**Motor-encoder-native motion control and localization for VEX V5 / PROS —
no tracking wheels required.**

<p align="center">
  <img src="docs/img/field.svg" alt="VeloLib coordinate frame" width="420"/>
</p>

```cpp
#include "velolib/api.hpp"

velolib::ProsSideEncoder lEnc(leftMotors), rEnc(rightMotors);
velolib::ProsPower power(leftMotors, rightMotors);
velolib::Chassis chassis(lEnc, rEnc, power,
                         {/*trackWidth*/ 12.5, /*wheelDia*/ 3.25,
                          /*gearRatio*/ 1.0});

void initialize() { chassis.calibrate(); }

void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(24, 24, 3000).wait();
    chassis.turnToHeading(90, 2000).wait();
}
```

## Why VeloLib

| | traditional (tracking wheels) | **VeloLib motor-only** |
|---|---|---|
| Extra sensors | 2–3 rotation kits + brackets | **none** |
| Setup time | 30–90 min mechanical | ~5 min software config |
| Position source | unpowered wheel pairs | the motors you already own |
| Cross-field drift | low | moderate (see *limitations*) |

LemLib deserves credit as the inspiration for the DX — VeloLib is an
**independent implementation** (own odometry math, HAL, controllers; no
LemLib code), differentiated by:

1. **Arc-exact integration** — every 10 ms step integrates along the arc the
   robot actually drove (midpoint-chord), not per-axis straight-line blends.
2. **Simulation-tested core** — identical equations ship to the brain and run
   in CI with synthetic encoders, including fault injection.
3. **Honest IMU fusion** — dynamic complementary weighting; degrades to pure
   encoder odometry when the gyro is absent/saturated (weights documented).
4. **Calibration calculators** — drive a tape-measured line, spin in a circle;
   get printed wheel-diameter/track-width/slip suggestions with the raw
   measurements shown.

## How localization works (short version)

Motor encoders report shaft rotation. Dividing by the gear ratio and wheel
circumference gives each side's **wheel arc**. Differential kinematics turn the
two arcs into forward distance and heading change; the midpoint arc update is

```
ds = (Δr + Δl)/2                  dθ = (Δr − Δl)/trackWidth
x' = x + ds·cos(θ + dθ/2)         y' = y + ds·sin(θ + dθ/2)
θ' = θ + dθ
```

Because the translation happens along the chord of the arc actually traversed
per tick, curves integrate accurately even at coarse 10 ms updates.

Full derivation, convention definitions, and calibration procedures:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Limitations (read this!)

- **Heading drift**: two opposed motor encoders measure rotation *indirectly*.
  Omni-wheel scrub and chassis flex bias it; expect growing error through
  aggressive turns unless you fit an IMU (supported) or calibrate slip factors.
- **No lateral sensing**: a sideways shove (defense, game objects) moves the
  robot without encoder signal. Tracking wheels solve this; VeloLib v0.1 does
  not carry them (roadmap v0.2).
- Physical parameters (mass, CG, motor curves) enrich the *motion model* —
  they are **not** part of position determination and cannot localize a robot
  by themselves.
- No accuracy number is claimed until it is measured on hardware; v0.1.0-alpha
  is **simulation-validated only**.

## Installation (PROS)

### 1. Register the depot (once per machine)

If you tried installing **before 0.1.0-alpha's depot-schema fix** and hit
`'str' object has no attribute 'metadata'`, purge the cached (broken) manifest
first — it lingers in the CLI cache even after the URL is corrected:

```powershell
# remove just the VeloLib depot entry, then re-add:
pros c rm-depot VeloLib
pros c add-depot VeloLib https://raw.githubusercontent.com/pringledingles/VeloLib/main/depot/stable.json
```

If `apply` then complains **`None@None is not applicable to Project … kernel@4.2.3`**,
your CLI cached the broken template as well — nuke the template cache once
and retry:

```powershell
pros c rm-user-files VeloLib   # clears the fetched-but-invalid template copy
pros c apply VeloLib
```

```bash
pros c add-depot VeloLib https://raw.githubusercontent.com/pringledingles/VeloLib/main/depot/stable.json
```

### 2. Apply it to your PROS project

```bash
cd your-robot-project
pros c apply VeloLib
```

This vendors VeloLib into your project (headers land on your include path,
sources are compiled with your binary — no prebuilt-library ABI surprises).

### 3. Include and configure

```cpp
#include "velolib/api.hpp"
```

A minimal wiring (comments mark the three numbers you must measure):

```cpp
pros::MotorGroup leftMotors ({-1, -2});   // reversed ports get a minus
pros::MotorGroup rightMotors({3, 4});

velolib::ProsSideEncoder lEnc(leftMotors), rEnc(rightMotors);
velolib::ProsPower power(leftMotors, rightMotors);
pros::Imu imu(11);                        // optional; delete line to skip

velolib::Chassis chassis(lEnc, rEnc, power,
    {/*trackWidth*/ 12.5, /*wheelDia*/ 3.25, /*gearRatio*/ 1.0},
    /*gyro*/ nullptr);                    // pass &velolib::ProsGyro{imu} if used

void initialize() { chassis.calibrate(); }
```

### 4. Verify the install

`pros build` succeeds with `velolib` in your project tree and
`#include "velolib/api.hpp"` resolving (IDE: add `./include` to IntelliSense
paths — PROS does this automatically).

### Prefer a walking start?

Use the **[competition template](template/)** — a full PROS project
(`template/` in this repo) with hardware-map section, brain-screen pose
dashboard, auton selector, and driver control pre-wired. Copy it (or
press *Use this template*) and fill in your measurements.

### Supported toolchain

| Component | Version |
|---|---|
| PROS kernel | 4.2.x (developed against 4.2.1) |
| PROS CLI | 3.4+ |
| Language | C++20 (`-std=c++20` set by the library) |
| VEX.brain firmware | V5 User SDK current |

## Calibration (quick)

1. **Wheel diameter** — run straight for a tape-measured 96″, then feed
   `calc::wheelDiameter(configured, tape, odomDist)`.
2. **Track width** — spin 10 full turns; feed encoder-heading sum vs true 3600°
   into `calc::trackWidth(...)`.
3. **Slip factors** — two symmetric runs; `calc::slipFactors(...)`.

Both suggested values *and* raw measurements are returned — verify the math
yourself before trusting the robot.

## API tour

| Call | Notes |
|---|---|
| `chassis.calibrate(bool imuToo)` | tare + IMU warmup; returns false on dead motor |
| `chassis.setPose(x, y, θ)` | field-frame seeding; θ° CCW |
| `chassis.getPose()/getTwist()` | live estimate + velocities |
| `moveToPoint(x, y, ms, params)` | carrot-guided point drive, `MotionHandle` |
| `turnToHeading(θ, ms, params)` / `turnToPoint(x, y, ms)` | turn primitives |
| `handle.cancel()/isSettled()/wait()` | async-safe motion control |
| `tank()/arcade()` | driver helpers with slew-free passthrough |

All motions run on **one** internal task at 10 ms — async by default, so
competition callbacks never block.

## Testing

```bash
cd tests && cmake -B build && cmake --build build && ./build/test_core
```

56 assertions across 19 scenarios: kinematics (straight/reverse/pivot/arc),
normalization, NaN poisoning, gyro-fusion weighting, PID (convergence, windup,
slew), exit conditions, calibration calculators, encoder resets, sensor-death
freeze behavior, and a closed-loop drive-to-point sim comparing estimated pose
to plant truth. **CI runs this on every push.**

| Layer | Status in v0.1.0-alpha |
|---|---|
| Unit (host, g++/clang) | ✅ 56/56 |
| PROS compile | ✅ toolchain-targeted build in CI |
| Simulated robot | ✅ closed-loop scenario |
| Physical V5 | ❌ not yet — no claims made |

## Supported versions

- PROS kernel **4.2.x** (built/CS-tested against 4.2.1 headers)
- C++20; arm-none-eabi-gcc via PROS toolchain (flagmed `-std=c++20`)

## Roadmap

- [x] v0.1 differential kinematics, PID, point/heading motions
- [ ] v0.2 boomerang `moveToPose`, pure pursuit, tracking-wheel opt-in, `Path`
- [ ] v0.3 motion chaining DSL, PP-profiled swerves (stretch)

## License

MIT — see [LICENSE](LICENSE). LemLib-inspired API ergonomics; 100% original
implementation.
