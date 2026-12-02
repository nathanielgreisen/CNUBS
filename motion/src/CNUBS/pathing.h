#pragma once
#include "CNUBS.h"
#include "heading.h"

struct EvaluatedPathing {
    Point position;
    Point firstDerivative;
    Point secondDerivative;
    float heading;
    HeadingDerivatives headingDerivatives;
    Point thirdDerivative{};
};

EvaluatedPathing evaluatePathing(const PreparedSpline& spline, float u, const HeadingSettings& settings);
