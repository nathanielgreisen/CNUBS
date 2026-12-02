#pragma once
#include "timeParameterization.h"
#include <cstdint>

// Preserve geometry and the tuned voltage model. Smooth the rest-to-rest
// parameter motion, then slow time to satisfy the sampled wheel limits.
std::optional<ParameterTimeLaw> createSmoothTimeLaw(const PreparedSpline& spline,
    const HeadingSettings& heading, const DriveSettings& settings,
    const ParameterTimeLaw& original, std::uint32_t samplePeriodMs);
