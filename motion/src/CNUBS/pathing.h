#pragma once
#include "CNUBS.h"
#include "heading.h"
#include "headingProfile.h"

struct EvaluatedPathing {
    Point position;
    Point firstDerivative;
    Point secondDerivative;
    float heading;
    HeadingDerivatives headingDerivatives;
};

// one mode for the entire spline 
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, float u, const HeadingSettings& settings);

// heading profile with heading changes
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, double u, const PreparedHeadingProfile& profile);
