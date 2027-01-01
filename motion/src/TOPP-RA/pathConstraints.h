#pragma once
#include "driveSettings.h"
#include "TVLQR/robotModel.h"
#include <vector>
#include <array>

struct LinearPathConstraint {
    double accelerationCoefficient;
    double squaredSpeedCoefficient;
    double upperBound;
};

struct PathConstraintSample {
    double u;
    std::vector<LinearPathConstraint> constraints;
};

struct PathConstraintPoint {
    double u;
    WheelPathCoefficients wheelCoefficients;
    DrivePathVoltageCoefficients voltageCoefficients;
};

std::vector<PathConstraintPoint> preparePathConstraintPoints(const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics,
    const PreparedSpline& spline, const PreparedHeadingProfile& headingSettings, const std::vector<double>& grid);
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::vector<PathConstraintPoint>& points, const std::vector<double>* pathSpeedEstimates = nullptr);
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next);
