#pragma once 
#include "passes.h"
#include <optional>
#include <vector>

std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
