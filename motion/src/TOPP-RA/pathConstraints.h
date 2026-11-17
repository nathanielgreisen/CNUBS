#pragma once
#include "driveSettings.h"
#include <vector>
#include <array>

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
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedSpline& spline, const HeadingSettings& headingSettings, int sampleCount = 201);
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next);
