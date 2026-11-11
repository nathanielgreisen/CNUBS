#pragma once
#include "driveKinematics.h"
#include <vector>

struct LinearPathConstraint {
    double accelerationCoefficient;
    double squaredSpeedCoefficient;
    double upperBound;
};

struct PathConstraintSample {
    float u; 
    std::vector<LinearPathConstraint> constraints;
};

std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients);
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::vector<Point>& controlPoints, 
    const std::vector<float>& knots, const HeadingSettings& headingSettings, int sampleCount = 101);