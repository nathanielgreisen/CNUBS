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
    double u;
    std::vector<LinearPathConstraint> constraints;
};

std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics, const PreparedSpline& spline, 
    const PreparedHeadingProfile& headingSettings, const std::vector<double>& grid, const std::vector<double>* pathSpeedEstimates = nullptr);
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next);
