# VeloLib Competition Template

A batteries-included **PROS project** pre-wired for VeloLib — the moral
equivalent of the community LemLib starter templates (Team 285C et al.), but
on VeloLib's motor-encoder odometry.

Two ways to start:

## Option A — "Use this template" on GitHub
If viewing this on GitHub, click **Use this template** → name your team repo → clone. Done.

## Option B — Inject into an existing PROS project
```bash
cd my-robot-project
# copy the pieces you need
cp -r <velolib-repo>/template/src/main.cpp src/main_velolib_template.cpp
cp <velolib-repo>/template/include/main.h include/
pros c apply VeloLib        # ensures the library itself is vendored
```

## What's pre-configured

| Piece | Where | What to edit |
|---|---|---|
| Hardware map (motors/signs) | `template/src/main.cpp` §1 | ports & polarities |
| Geometry (track width etc.) | §2 | your real measurements |
| IMU hook-up | §1 (optional — delete `&gyro` arg to run encoder-only) | port number |
| PID tuning knobs | §3 comments | raise P → damp with D |
| Brain-screen pose dashboard | `screenTaskFn` | nothing — it just works |
| Autonomous routes + selector | `autonomous()` + brain buttons | your strategy |
| Driver control (arcade) | `opcontrol()` | feel tweaks |

## First-flash checklist

1. `pros c add-depot VeloLib https://raw.githubusercontent.com/pringledingles/VeloLib/main/depot/stable.json`
2. `pros c apply VeloLib`
3. Confirm `GEOMETRY` numbers match reality (tape measure beats eyeballing).
4. `pros build` → `pros upload` → let it sit still through the 2 s IMU warmup.
5. Drive gently; watch pose numbers track reality; run the calibration wizard
   from `examples/calibration/` when you want to squeeze out drift.

> VeloLib is **alpha** software — motion primitives are simulation-validated;
> physical-world accuracy numbers are still being gathered. Expect to tune.
