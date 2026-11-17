#pragma once
#include "trajectory.h"
#include <optional>
#include <array>

std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState);