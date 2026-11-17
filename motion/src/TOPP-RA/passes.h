#pragma once
#include "pathConstraints.h"
#include <optional>
#include <vector>

struct SquaredSpeedInterval {
    double minimum;
    double maximum;
};

std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval);
std::optional<std::vector<SquaredSpeedInterval>> computeBackwardPass(const std::vector<PathConstraintSample>& samples, const std::vector<std::vector<LinearPathConstraint>>& segmentConstraints, double endingParameterSpeed = 0.0);
std::optional<double> calculateForwardAcceleration(const std::vector<LinearPathConstraint>& constraints, double deltaU, double squaredSpeed, const SquaredSpeedInterval& nextInterval);
std::optional<std::vector<double>> computeForwardPass(const std::vector<PathConstraintSample>& samples, const std::vector<std::vector<LinearPathConstraint>>& segmentConstraints, const std::vector<SquaredSpeedInterval>& intervals, double startingParameterSpeed = 0.0);
