#pragma once 
#include "passes.h"
#include <optional>
#include <vector>

struct ParameterState {
    double u;
    double speed;
    double acceleration;
};

std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
std::optional<ParameterState> evaluateParameterState(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult, 
    const std::vector<double>& timestamps, double time);
