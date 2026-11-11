#pragma once
#include "pathConstraints.h"
#include <optional>

// These files compute both the backwards and forward TOPP-RA passes

struct SquaredSpeedInterval {
    double minimum;
    double maximum;
};

std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval);
std::optional<std::vector<SquaredSpeedInterval>> computeBackwardPass(const std::vector<PathConstraintSample>& samples, double endingParameterSpeed = 0.0);
std::optional<double> calculateForwardAcceleration(const std::vector<LinearPathConstraint>& constraints, double deltaU, double squaredSpeed, const SquaredSpeedInterval& nextInterval);
