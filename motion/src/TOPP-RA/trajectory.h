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

struct TrajectoryPlan {
    // geometry and heading settings
    std::vector<Point> controlPoints;
    std::vector<float> knots;
    HeadingSettings headingSettings;

    // parameter settings
    std::vector<PathConstraintSample> samples;
    ForwardPassResult forwardResult;
    std::vector<double> timestamps;
};

std::optional<TrajectoryState> evaluateTrajectoryState(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& headingSettings, const ParameterState& parameterState);
std::optional<TrajectoryPlan> planTrajectory(const DriveSettings& driveSettings, const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& headingSettings, 
    int sampleCount = 101, double startingParameterSpeed = 0.0, double endingParameterSpeed = 0.0);
