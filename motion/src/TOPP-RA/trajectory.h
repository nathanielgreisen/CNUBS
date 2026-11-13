#pragma once
#include "timeParameterization.h"
#include "CNUBS/heading.h"
#include "driveSettings.h"
#include <optional>
#include <variant>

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

// error types
enum class PlanningError {
    InvalidDriveSettings,
    InvalidStartingSpeed,
    InvalidEndingSpeed,
    BackwardPassFailed,
    ForwardPassFailed,
    TimestampCalculationFailed,
};

struct TrajectoryPlan {
    // geometry and heading settings
    PreparedSpline spline;
    HeadingSettings headingSettings;

    // parameter settings (u, squared speed, acceleration) per timestamp
    ParameterTimeLaw timeLaw;
};

using TrajectoryPlanResult = std::variant<TrajectoryPlan, PlanningError>;
std::optional<TrajectoryState> evaluateTrajectoryState(const EvaluatedSpline& sample, const HeadingSettings& headingSettings, const ParameterState& parameterState);
TrajectoryPlanResult planTrajectory(const DriveSettings& driveSettings, const PreparedSpline& spline, const HeadingSettings& headingSettings,
    int sampleCount = 101, double startingParameterSpeed = 0.0, double endingParameterSpeed = 0.0);
