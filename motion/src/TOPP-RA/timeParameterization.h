#pragma once
#include "pathConstraints.h"
#include <optional>

struct SquaredSpeedInterval {
    double minimum;
    double maximum;
};

std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval);
