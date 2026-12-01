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

// pathSpeedEstimates: path speed (u') per sample from a previous plan, used to place the voltage-model tangents.
// nullptr = first pass, which uses a fixed speed/acceleration voltage split instead.
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedSpline& spline, const HeadingSettings& headingSettings, int sampleCount = 201, const std::vector<double>* pathSpeedEstimates = nullptr);
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next);
