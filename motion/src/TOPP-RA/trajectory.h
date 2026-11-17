#pragma once
#include "timeParameterization.h"
#include "driveSettings.h"
#include <optional>
#include <variant>
#include <array>
#include <vector>
#include <cstdint>

// all units in millimetres and radians
struct TrajectoryReferenceSample {
    std::uint32_t time_ms;

    // x, y, heading, velocityX, velocityY, angularVelocity
    std::array<float, 6> nominal_state;

    std::array<float, 8> nominal_voltage;
};

class Trajectory {
    public: 
        Trajectory(const PreparedSpline& spline, const HeadingSettings& headingSettings, const DriveSettings& settings, ParameterTimeLaw timeLaw, const std::array<WheelKinematics, 8>& kinematics);
        
        // prepares and saves samples; returns their final count
        std::optional<std::size_t> prepareSamples(std::uint32_t samplePeriodMs);

        // retrieve single prepared sample by index
        std::optional<TrajectoryReferenceSample> getSample(std::size_t index) const;
    
    private:
        PreparedSpline spline;
        HeadingSettings headingSettings;
        DriveSettings settings;
        ParameterTimeLaw timeLaw;
        std::array<WheelKinematics, 8> kinematics;
        std::vector<TrajectoryReferenceSample> samples;

        std::optional<std::vector<TrajectoryReferenceSample>> buildTrajectoryTable(std::uint32_t samplePeriodMs) const;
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

using TrajectoryResult = std::variant<Trajectory, PlanningError>;
TrajectoryResult planTrajectory(const DriveSettings& driveSettings, const PreparedSpline& spline, const HeadingSettings& headingSettings,
    int sampleCount = 201, double startingParameterSpeed = 0.0, double endingParameterSpeed = 0.0);
