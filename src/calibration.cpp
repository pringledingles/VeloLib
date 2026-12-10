// VeloLib — calibration.cpp
#include "velolib/calibration.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace velolib::calc {

CalResult wheelDiameter(double configuredDia, double tapeInches,
                        double reportedInches) {
    if (configuredDia <= 0.5 || configuredDia > 20.0 ||
        tapeInches <= 0.0 || std::fabs(reportedInches) < 1e-3)
        throw std::invalid_argument("wheelDiameter: inputs out of range");
    const double suggested = configuredDia * tapeInches / reportedInches;
    return {suggested, reportedInches};
}

CalResult trackWidth(double configuredTw, double encoderHeadingSumDeg,
                     double trueHeadingSumDeg) {
    if (configuredTw <= 1.0 || configuredTw > 60.0 ||
        std::fabs(trueHeadingSumDeg) < 1e-3)
        throw std::invalid_argument("trackWidth: degenerate measurement");
    // Over-reported encoder heading ⇒ geometric track width too LARGE.
    const double suggested = configuredTw *
        encoderHeadingSumDeg / trueHeadingSumDeg;
    return {suggested, encoderHeadingSumDeg};
}

CalResult gearRatio(double shaftRpmMeasured, double wheelSurfaceInPerSec,
                    double wheelDiaInch) {
    if (shaftRpmMeasured <= 1.0 || wheelSurfaceInPerSec <= 0.5 ||
        wheelDiaInch <= 0.5)
        throw std::invalid_argument("gearRatio: inputs out of range");
    const double wheelRpm = wheelSurfaceInPerSec * 60.0 /
                            (M_PI * wheelDiaInch);
    const double suggested = shaftRpmMeasured / wheelRpm;
    return {suggested, wheelRpm};
}

SlipPair slipFactors(double idealPathIn, double leftArcIn,
                     double rightArcIn) {
    if (idealPathIn < 1.0)
        throw std::invalid_argument("slipFactors: run too short");
    const double l = leftArcIn / idealPathIn;
    const double r = rightArcIn / idealPathIn;
    // Clamp to sane bounds; values >1.2 indicate measurement error, not slip.
    return {std::clamp(l, 0.5, 1.2), std::clamp(r, 0.5, 1.2)};
}

} // namespace velolib::calc
