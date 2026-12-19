#pragma once
#include "driveSettings.h"
#include <vector>
#include <array>

struct PreparedDriveDynamics;

struct LinearPathConstraint {
    double accelerationCoefficient;
    double squaredSpeedCoefficient;
    double upperBound;
};

struct PathConstraintSample {
    float u; 
    std::vector<LinearPathConstraint> constraints;
};

std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics, const PreparedSpline& spline, 
    const PreparedHeadingProfile& headingSettings, int sampleCount = 201, const std::vector<double>* pathSpeedEstimates = nullptr);
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next);
