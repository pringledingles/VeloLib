// VeloLib — calibration.hpp
// Calibration calculators + guided routines. The pure calculators are the
// source of truth (unit-tested); PROS routines orchestrate encoder reads.
#pragma once
#include "velolib/types.hpp"

namespace velolib {

/// Calculators — every one returns BOTH the suggested value and the raw
/// measurement used, so teams can verify the arithmetic on paper.
namespace calc {

struct CalResult { double suggested; double measured; };

/** Wheel diameter from a straight line: robot traveled `tape` inches and the
 * encoder-summed wheel arc reported `reported` inches (BEFORE diameter trim —
 * i.e. using the configured diameter). Because arc ∝ diameter:
 *   dia' = dia * tape / reported */
CalResult wheelDiameter(double configuredDia, double tapeInches,
                        double reportedInches);

/** Track width from in-place rotation. With encoders summing to
 * encDeltaHeading (deg) while the TRUE rotation was trueDeltaHeading (IMU or
 * protractor-measured), the implied track width is:
 *   tw' = tw * enc / true */
CalResult trackWidth(double configuredTw, double encoderHeadingSumDeg,
                     double trueHeadingSumDeg);

/** External gearing sanity from a free-wheel straight run: wheel RPM should
 * equal shaftRpm / gearRatio. Returns motor-revs-per-wheel-rev. */
CalResult gearRatio(double shaftRpmMeasured, double wheelSurfaceInPerSec,
                    double wheelDiaInch);

/** Left/right slip scalars from two straight runs (forward & mirrored):
 * the trustworthy reference is the longer of {encoder sum, IMU-integrated
 * path}. Returns per-side multipliers ≤ 1.2. */
struct SlipPair { double left; double right; };
SlipPair slipFactors(double idealPathIn, double leftArcIn, double rightArcIn);

} // namespace calc

// ---- PROS-side guided routines live in pros_adapters (see examples/) ------

} // namespace velolib
