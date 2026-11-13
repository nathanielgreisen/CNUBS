#pragma once
#include "trajectory.h"
#include "voltages.h"
#include <cstdint>
#include <optional>
#include <vector>

struct TrajectoryReferenceSample {
    std::uint32_t time_us;

    // x, y, heading, velocityX, velocityY, angularVelocity
    float state[6];

    float nominal_voltage[8];
};

std::optional<std::vector<TrajectoryReferenceSample>> buildTrajectoryTable(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t samplePeriodUs = 10000);
