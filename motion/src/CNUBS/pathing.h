#pragma once
#include "CNUBS.h"
#include "heading.h"

struct EvaluatedPathing {
    float u;
    Point position;
    Point firstDerivative;
    Point secondDerivative;
    float heading;
    HeadingDerivatives headingDerivatives;
};

EvaluatedPathing evaluatePathing(const PreparedSpline& spline, float u, const HeadingSettings& settings);
