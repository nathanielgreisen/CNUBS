#pragma once
#include "timeParameterization.h"
#include "driveSettings.h"
#include <variant>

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
TrajectoryPlanResult planTrajectory(const DriveSettings& driveSettings, const PreparedSpline& spline, const HeadingSettings& headingSettings,
    int sampleCount = 101, double startingParameterSpeed = 0.0, double endingParameterSpeed = 0.0);
