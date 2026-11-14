#include "trajectoryTable.h"
#include <cmath>
#include <limits>
#include <utility>

// returns planned robot motion for each given time state
std::optional<TrajectoryState> evaluateTrajectoryState(const EvaluatedPathing& sample, const ParameterState& parameterState) {
    // parameter values
    const double parameterSpeed = parameterState.speed;
    const double parameterAcceleration = parameterState.acceleration;
    const double squaredParameterSpeed = parameterSpeed * parameterSpeed;

    // position and heading values
    const Point& position = sample.position;
    const Point& firstDerivative = sample.firstDerivative;
    const Point& secondDerivative = sample.secondDerivative;
    const double heading = sample.heading;
    const HeadingDerivatives headingDerivatives = sample.headingDerivatives;

    TrajectoryState state{};
    state.x = position.x;
    state.y = position.y;
    state.heading = heading;

    // convert derivatives with respect to u to velocities
    state.velocityX = firstDerivative.x * parameterSpeed;
    state.velocityY = firstDerivative.y * parameterSpeed;
    state.angularVelocity = headingDerivatives.first * parameterSpeed;

    // convert derivatives with respect to u to accelerations
    state.accelerationX = secondDerivative.x * squaredParameterSpeed + firstDerivative.x * parameterAcceleration;
    state.accelerationY = secondDerivative.y * squaredParameterSpeed + firstDerivative.y * parameterAcceleration;
    state.angularAcceleration = headingDerivatives.second * squaredParameterSpeed + headingDerivatives.first * parameterAcceleration;

    // check validities
    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.heading) || !std::isfinite(state.velocityX) || !std::isfinite(state.velocityY) || !std::isfinite(state.angularVelocity) ||
        !std::isfinite(state.accelerationX) || !std::isfinite(state.accelerationY) || !std::isfinite(state.angularAcceleration)) {
            return std::nullopt;
        }

    return state;
}

// returns an array of all 8 motor voltages at one instant
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState) {
    const double squaredParameterSpeed = parameterState.speed * parameterState.speed;
    std::array<double, 8> voltages{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const double c = coefficients.speedCoefficient[i];
        const double cPrime = coefficients.speedCoefficientDerivative[i];

        // convert parameter motion to wheel angular motion 
        const double wheelSpeed = c * parameterState.speed;
        const double wheelAcceleration = c * parameterState.acceleration + cPrime * squaredParameterSpeed;

        // determine the direction of friction compensation
        double direction = 0.0;

        if (wheelSpeed > 0.0) {
            direction = 1.0;
        } else if (wheelSpeed < 0.0) {
            direction = -1.0;
        }

        // estimate voltage needed for the planned wheel motion
        const double voltage = wheel.kS * direction + wheel.kV * wheelSpeed + wheel.kA * wheelAcceleration;

        if (!std::isfinite(voltage) || std::abs(voltage) > settings.maximumVoltage) {
            return std::nullopt;
        }

        voltages[i] = voltage;
    }

    return voltages;
}

// calcuales robot motion at a given time
std::optional<TrajectoryState> evaluateRobotStateAtTime(const TrajectoryPlan& plan, std::uint32_t timeMs) {
    // returns u, paramter speed, and parameter acceleration
    const auto parameterState = plan.timeLaw.evaluate(timeMs);

    // check validity
    if (!parameterState) {
        return std::nullopt;
    }

    // return position, heading, and spline dervitives at u
    const EvaluatedPathing pathSample = evaluatePathing(plan.spline, static_cast<float>(parameterState->u), plan.headingSettings);

    // returns converted inputs into robot velocities and acclerations
    return evaluateTrajectoryState(pathSample, *parameterState);
}

// wrapper for calculating time, wheel kinematics, and voltage calculations
std::optional<std::array<double, 8>> evaluateVoltagesAtTime(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t timeMs) {
    // check validitiy
    if (!areKinematicSettingsValid(settings) || !areVoltageSettingsValid(settings)) {
        return std::nullopt;
    }
    
    // find position, speed, and acceleration at given time
    const auto parameterState = plan.timeLaw.evaluate(timeMs);

    if (!parameterState) {
        return std::nullopt;
    }
    
    const auto kinematics = prepareDriveKinematics(settings);
    const EvaluatedPathing sample = evaluatePathing(plan.spline, static_cast<float>(parameterState->u), plan.headingSettings);
    const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);

    // convert planned parameter motion into eight voltages
    return calculateVoltages(settings, coefficients, *parameterState);
}

// returns a complete trajectory at the given time sample
std::optional<std::vector<TrajectoryReferenceSample>> buildTrajectoryTable(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t samplePeriodMs) {
    // check validity
    if (!areKinematicSettingsValid(settings) || !areVoltageSettingsValid(settings)) {
        return std::nullopt;
    }
    if (samplePeriodMs == 0) {
        return std::nullopt;
    }

    const double durationMs = plan.timeLaw.duration();

    // check before rounding and converting to teh exported integer type
    if (!std::isfinite(durationMs) || durationMs <= 0.0 || durationMs > std::numeric_limits<std::uint32_t>::max()) {
        return std::nullopt;
    }

    // positive durations truncated to whole milliseconds
    const std::uint32_t finalTimeMs = static_cast<std::uint32_t>((durationMs));
    std::vector<TrajectoryReferenceSample> table;
    const bool needsHeadingUnwrap = std::holds_alternative<TangentHeadingSetting>(plan.headingSettings) || std::holds_alternative<LockHeadingSetting>(plan.headingSettings);

    // helper function to calculate and append one complete reference row
    const auto kinematics = prepareDriveKinematics(settings);
    auto appendSample = [&](double timeMs, std::uint32_t timestampMs) -> bool {
        const auto parameterState = plan.timeLaw.evaluate(timeMs);
        if (!parameterState) {
            return false;
        }

        const EvaluatedPathing sample = evaluatePathing(plan.spline, static_cast<float>(parameterState->u), plan.headingSettings);
        const auto robotState = evaluateTrajectoryState(sample, *parameterState);

        if (!robotState) {
            return false;
        }

        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);
        const auto voltages = calculateVoltages(settings, coefficients, *parameterState);

        if (!voltages) {
            return false;
        }

        TrajectoryReferenceSample row{timestampMs,
            {
                static_cast<float>(robotState->x),
                static_cast<float>(robotState->y),
                static_cast<float>(robotState->heading),
                static_cast<float>(robotState->velocityX),
                static_cast<float>(robotState->velocityY),
                static_cast<float>(robotState->angularVelocity)
            }, {}
        };

        // unwrap heading
        if (needsHeadingUnwrap && !table.empty()) {
            row.nominal_state[2] = unwrapHeading(row.nominal_state[2], table.back().nominal_state[2]);
        }

        for (std::size_t i = 0; i < voltages->size(); i++) {
            row.nominal_voltage[i] = static_cast<float>((*voltages)[i]);
        }

        // check validation
        for (float value : row.nominal_state) {
            if (!std::isfinite(value)) {
                return false;
            }
        }

        for (float value : row.nominal_voltage) {
            if (!std::isfinite(value)) {
                return false;
            }
        }

        table.push_back(row);
        return true;
    };

    // generate regular millisecond timestamps
    for (std::uint64_t timeMs = 0; timeMs < finalTimeMs; timeMs += samplePeriodMs) {
        const double time = static_cast<double>(timeMs);

        if (!appendSample(time, static_cast<std::uint32_t>(timeMs))) {
            return std::nullopt;
        }
    }

    if (!appendSample(durationMs, finalTimeMs)) {
        return std::nullopt;
    }

    return table; 
}

// saves supplied plan and settings for later usage calls
TrajectorySamples::TrajectorySamples(const TrajectoryPlan& plan, const DriveSettings& settings)
    : plan(plan), settings(settings) {
}

// prepares the samples and returns the final sample count (PASSED to frontend)
std::optional<std::size_t> TrajectorySamples::prepareSamples(std::uint32_t samplePeriodMs) {
    // clear any previously prepared samples
    samples.clear();

    // calcuates all samples
    auto table = buildTrajectoryTable(plan, settings, samplePeriodMs);
    if (!table) {
        return std::nullopt;
    }

    samples = std::move(*table);
    return samples.size();
}

// returns single prepared sample by index (PASSED to frontend)
std::optional<TrajectorySample> TrajectorySamples::getSample(std::size_t index) const {
    // input validity
    if (index >= samples.size()) {
        return std::nullopt;
    }

    const TrajectoryReferenceSample& row = samples[index];
    TrajectorySample result{};

    // saves nominal_state into array
    for (std::size_t i = 0; i < result.nominal_state.size(); i++) {
        result.nominal_state[i] = row.nominal_state[i];
    }

    // saves nominal_voltage into array
    for (std::size_t i = 0; i < result.nominal_voltage.size(); i++) {
        result.nominal_voltage[i] = row.nominal_voltage[i];
    }

    return result;
}
