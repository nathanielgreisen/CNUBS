#pragma once
#include "driveKinematics.h"
#include "timeParameterization.h"
#include <array>
#include <optional>

// returns eight planned feedforward voltages for one parameter state
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState);
