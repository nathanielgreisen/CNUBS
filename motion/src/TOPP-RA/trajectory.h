#pragma once
#include "driveSettings.h"
#include <variant>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

struct TrajectoryReferenceSample {
    std::uint32_t time_ms; // milliseconds

    // x, y, heading, velocityX, velocityY, angularVelocity
    std::array<float, 6> nominal_state; // mm, mm, rad, mm/s, mm/s, rad/s

    std::array<float, 8> nominal_voltage; // volts

    std::optional<std::array<std::array<double, 6>, 8>> feedbackGain;    

    std::optional<std::array<std::array<double, 8>, 8>> correctionCost;
};

// error types
enum class PlanningError {
    InvalidVoltageSettings,
    InvalidDuration,
    TimeLawEvaluationFailed,
    NonFiniteOutput,
    VoltageLimitExceeded,
    InvalidDriveSettings,
    InvalidStartingSpeed,
    InvalidEndingSpeed,
    BackwardPassFailed,
    ForwardPassFailed,
    TimestampCalculationFailed,
    NoActivePath,
    InvalidSamplePeriod,
    DriveDynamicsPreparationFailed,
    TVLQRPreparationFailed,
    TVLQRGainsDoNotExist,
    MotorCurrentLimitExceeded, 
    BatteryCurrentLimitExceeded,
    WheelSpeedLimitExceeded,
    WheelAccelerationLimitExceeded
};
using PrepareSamplesResult = std::variant<std::size_t, PlanningError>;

// combines spline data and heading settings or heading ranges
void setActivePath(const PreparedSpline& spline, const HeadingSettings& heading);
void setActivePath(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& ranges);

// prepares and saves samples; returns their final count
PrepareSamplesResult prepareSamples(std::uint32_t samplePeriodMs); //TODO: will be deleted
PrepareSamplesResult prepareSamples(std::uint32_t samplePeriodMs, const RobotConfig& config);

// retrieve single prepared sample by index
TrajectoryReferenceSample getSample(std::size_t index);
