#pragma once
#include "driveKinematics.h"
#include "timeParameterization.h"
#include "trajectory.h"
#include <array>
#include <optional>

// returns eight planned feedforward voltages for one parameter state
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState);

// returns eight planned feedforward voltages at the requested time
std::optional<std::array<double, 8>> evaluateVoltagesAtTime(const TrajectoryPlan& plan, const DriveSettings& settings, double time);
