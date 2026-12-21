#pragma once
#include "CNUBS.h"
#include "heading.h"
#include "headingProfile.h"

struct EvaluatedPathing {
    Point position;
    Point firstDerivative;
    Point secondDerivative;
    float heading;
    float headingFirstDerivative;
    float headingSecondDerivative;
};

// heading profile with heading changes
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, double u, const PreparedHeadingProfile& profile);
