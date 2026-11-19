#pragma once
#include "timeParameterization.h"
#include "driveSettings.h"
#include <optional>
#include <variant>
#include <array>
#include <vector>
#include <cstdint>

struct TrajectoryReferenceSample {
    std::uint32_t time_ms; // milliseconds

    // x, y, heading, velocityX, velocityY, angularVelocity
    std::array<float, 6> nominal_state; // mm, mm, rad, mm/s, mm/s, rad/s

    std::array<float, 8> nominal_voltage; // volts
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
};
using PrepareSamplesResult = std::variant<std::size_t, PlanningError>;
using TrajectoryTableResult = std::variant<std::vector<TrajectoryReferenceSample>, PlanningError>;

class Trajectory {
    public: 
        Trajectory(const PreparedSpline& spline, const HeadingSettings& headingSettings, const DriveSettings& settings, 
            int sampleCount = 201, double startingParameterSpeed = 0.0, double endingParameterSpeed = 0.0);
        
        // prepares and saves samples; returns their final count
        PrepareSamplesResult prepareSamples(std::uint32_t samplePeriodMs);

        // retrieve single prepared sample by index
        TrajectoryReferenceSample getSample(std::size_t index) const;
    
    private:
        PreparedSpline spline;
        HeadingSettings headingSettings;
        DriveSettings settings;
        int sampleCount;
        double startingParameterSpeed;
        double endingParameterSpeed;
        std::optional<ParameterTimeLaw> timeLaw;
        std::array<WheelKinematics, 8> kinematics{};
        std::vector<TrajectoryReferenceSample> samples;
        std::optional<PlanningError> planTimeLaw();
        TrajectoryTableResult buildTrajectoryTable(std::uint32_t samplePeriodMs) const;
};
