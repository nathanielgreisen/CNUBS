#pragma once
#include "heading.h"
#include "headingTransition.h"
#include <variant>
#include <vector>

using TrackingHeadingSetting = std::variant<
    TangentHeadingSetting,
    LockHeadingSetting
>;

EvaluatedHeading evaluateRawTrackingHeading(const PreparedSpline& spline, float u, const TrackingHeadingSetting& setting);
