#pragma once
#include "trajectory.h"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>
#include <array>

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

struct TrajectoryReferenceSample {
    std::uint32_t time_ms;

    // x, y, heading, velocityX, velocityY, angularVelocity
    float nominal_state[6];

    float nominal_voltage[8];
};

// values returned to frontend
struct TrajectorySample {
    // x, y, heading, velocityX, velocityY, angularVelocity
    std::array<float, 6> nominal_state;

    // final voltages for all eight motors 
    std::array<float, 8> nominal_voltage;
};

class TrajectorySamples {
    public: 
        TrajectorySamples(const TrajectoryPlan& plan, const DriveSettings& settings);
        
        // prepares and saves samples; returns their final count
        std::optional<std::size_t> prepareSamples(std::uint32_t samplePeriodMs);

        // retrieve single prepared sample by index
        std::optional<TrajectorySample> getSample(std::size_t index) const;
    
    private:
        TrajectoryPlan plan;
        DriveSettings settings;
        std::vector<TrajectoryReferenceSample> samples;
};

std::optional<TrajectoryState> evaluateTrajectoryState(const EvaluatedPathing& sample, const ParameterState& parameterState);
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState);
std::optional<TrajectoryState> evaluateRobotStateAtTime(const TrajectoryPlan& plan, std::uint32_t timeMs);
std::optional<std::array<double, 8>> evaluateVoltagesAtTime(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t timeMs);
std::optional<std::vector<TrajectoryReferenceSample>> buildTrajectoryTable(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t samplePeriodMs = 10);
