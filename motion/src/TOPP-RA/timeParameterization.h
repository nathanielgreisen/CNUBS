#pragma once
#include "pathConstraints.h"
#include <optional>

// These files compute both the backwards and forward TOPP-RA passes

struct SquaredSpeedInterval {
    double minimum;
    double maximum;
};

struct ForwardPassResult {
    // one squared parameter speed per sample
    std::vector<double> squaredSpeeds;
    // one acceleration parameter per segment between samples
    std::vector<double> accelerations;
};

std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval);
std::optional<std::vector<SquaredSpeedInterval>> computeBackwardPass(const std::vector<PathConstraintSample>& samples, double endingParameterSpeed = 0.0);
std::optional<double> calculateForwardAcceleration(const std::vector<LinearPathConstraint>& constraints, double deltaU, double squaredSpeed, const SquaredSpeedInterval& nextInterval);
std::optional<ForwardPassResult> computeForwardPass(const std::vector<PathConstraintSample>& samples, const std::vector<SquaredSpeedInterval>& intervals, double startingParameterSpeed = 0.0);
