#pragma once
#include "timeParameterization.h"
#include "CNUBS/heading.h"
#include <optional>

// all units in millimeters and radians
struct TrajectoryState {
    double x;
    double y;
    double heading;

    double velocityX;
    double velocityY;
    double angularVelocity;

    double accelerationX;
    double accelerationY;
    double angularAcceleration;
};

std::optional<TrajectoryState> evaluateTrajectoryState(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& headingSettings, const ParameterState& ParameterState);
