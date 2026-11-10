#pragma once
#include "driveKinematics.h"
#include <vector>

struct LinearPathConstraint {
    float accelerationCoefficient;
    float squaredSpeedCoefficient;
    float upperBound;
};

std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients);