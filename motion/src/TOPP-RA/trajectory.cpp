#include "trajectory.h"
#include <cmath>
#include <utility>
#include <limits>
#include <cassert>

// returns an array of all 8 motor voltages at one instant
static std::variant<std::array<double, 8>, PlanningError> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState) {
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

        // check validity
        if (!std::isfinite(voltage)) {
            return PlanningError::NonFiniteOutput;
        }
        if (std::abs(voltage) > settings.maximumVoltage) {
            return PlanningError::VoltageLimitExceeded;
        }

        voltages[i] = voltage;
    }

    return voltages;
}

// returns a complete trajectory at the given time sample
TrajectoryTableResult Trajectory::buildTrajectoryTable(std::uint32_t samplePeriodMs) const {
    // check validity
    assert(timeLaw.has_value());

    const double durationMs = timeLaw->duration();

    // check before rounding and converting to teh exported integer type
    if (!std::isfinite(durationMs) || durationMs <= 0.0 || durationMs > std::numeric_limits<std::uint32_t>::max()) {
        return PlanningError::InvalidDuration;
    }

    // positive durations are rounded to whole milliseconds
    const std::uint32_t finalTimeMs = static_cast<std::uint32_t>((durationMs));
    std::vector<TrajectoryReferenceSample> table;
    const std::uint64_t regularSampleCount = (static_cast<std::uint64_t>(finalTimeMs) + samplePeriodMs - 1) / samplePeriodMs;
    table.reserve(static_cast<std::size_t>(regularSampleCount + 1));
    const bool needsHeadingUnwrap = std::holds_alternative<TangentHeadingSetting>(headingSettings) || std::holds_alternative<LockHeadingSetting>(headingSettings);

    // helper function to calculate and append one complete reference row
    auto appendSample = [&](double timeMs, std::uint32_t timestampMs) -> std::optional<PlanningError> {
        const auto parameterState = timeLaw->evaluate(timeMs);
        if (!parameterState) {
            return PlanningError::TimeLawEvaluationFailed;
        }

        const EvaluatedPathing sample = evaluatePathing(spline, static_cast<float>(parameterState->u), headingSettings);

        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);
        const auto voltages = calculateVoltages(settings, coefficients, *parameterState);

        if (const auto* error = std::get_if<PlanningError>(&voltages)) {
            return *error;
        }

        TrajectoryReferenceSample row{timestampMs,
            {
                sample.position.x,
                sample.position.y,
                sample.heading,
                static_cast<float>(sample.firstDerivative.x * parameterState->speed),
                static_cast<float>(sample.firstDerivative.y * parameterState->speed),
                static_cast<float>(sample.headingDerivatives.first * parameterState->speed)
            }, {}
        };

        // unwrap heading
        if (needsHeadingUnwrap && !table.empty()) {
            row.nominal_state[2] = unwrapHeading(row.nominal_state[2], table.back().nominal_state[2]);
        }

        const auto& voltageValues = std::get<std::array<double, 8>>(voltages);
        for (std::size_t i = 0; i < voltageValues.size(); i++) {
            row.nominal_voltage[i] = static_cast<float>(voltageValues[i]);
        }

        // check validation
        for (float value : row.nominal_state) {
            if (!std::isfinite(value)) {
                return PlanningError::NonFiniteOutput;
            }
        }

        for (float value : row.nominal_voltage) {
            if (!std::isfinite(value)) {
                return PlanningError::NonFiniteOutput;
            }
        }

        table.push_back(row);
        return std::nullopt;
    };

    // generate regular millisecond timestamps
    for (std::uint64_t timeMs = 0; timeMs < finalTimeMs; timeMs += samplePeriodMs) {
        const double time = static_cast<double>(timeMs);

        if (const auto error = appendSample(time, static_cast<std::uint32_t>(timeMs))) {
            return *error;
        }
    }

    if (const auto error = appendSample(durationMs, finalTimeMs)) {
        return *error;
    }

    return table; 
}

// stores geometry, drive settings, and planning inputs
Trajectory::Trajectory(const PreparedSpline& spline, const HeadingSettings& headingSettings, const DriveSettings& settings, 
    int sampleCount, double startingParameterSpeed, double endingParameterSpeed)
    : spline(spline), headingSettings(headingSettings), settings(settings), sampleCount(sampleCount),
    startingParameterSpeed(startingParameterSpeed), endingParameterSpeed(endingParameterSpeed) {
}

// prepares the samples and returns the final sample count (PASSED to frontend)
PrepareSamplesResult Trajectory::prepareSamples(std::uint32_t samplePeriodMs) {
    // clear any previously prepared samples
    samples.clear();

    // check validity
    if (!timeLaw) {
        const auto error = planTimeLaw();
        if (error) {
            return *error;
        }
    }

    // calcuates all samples
    auto table = buildTrajectoryTable(samplePeriodMs);
    if (const auto* error = std::get_if<PlanningError>(&table)) {
        return *error;
    }

    samples = std::move(std::get<std::vector<TrajectoryReferenceSample>>(table));
    return samples.size();
}

// returns single prepared sample by index (PASSED to frontend)
TrajectoryReferenceSample Trajectory::getSample(std::size_t index) const {
    return samples.at(index);
}

// runs TOPP-RA and caches time law
std::optional<PlanningError> Trajectory::planTimeLaw() {
    // check input validity
    if (!areKinematicSettingsValid(settings)) {
        return PlanningError::InvalidDriveSettings;
    }
    if (!std::isfinite(startingParameterSpeed) || startingParameterSpeed < 0.0) {
        return PlanningError::InvalidStartingSpeed;
    }
    if (!std::isfinite(endingParameterSpeed) || endingParameterSpeed < 0.0) {
        return PlanningError::InvalidEndingSpeed;
    }
    if (!areVoltageSettingsValid(settings)) {
        return PlanningError::InvalidVoltageSettings;
    }

    // TODO: include the full motor-voltage model in trajectory planning
    // currently, voltage feasibility is checked only during output sampling, 
    // but planning may succeed even when sample preparation fails

    // wheel setting and constraints along the spline
    kinematics  = prepareDriveKinematics(settings);
    auto constraintSamples = samplePathConstraints(settings, kinematics, spline, headingSettings, sampleCount);

    // stores constraints for each segment
    std::vector<std::vector<LinearPathConstraint>> segmentConstraints;
    segmentConstraints.reserve(constraintSamples.size() - 1);

    for (std::size_t i = 0; i + 1 < constraintSamples.size(); i++) {
        segmentConstraints.push_back(calculateSegmentConstraints(constraintSamples[i], constraintSamples[i + 1]));
    }

    // backward TOPP-RA pass
    const auto intervals = computeBackwardPass(constraintSamples, segmentConstraints, endingParameterSpeed);
    if (!intervals) {
        return PlanningError::BackwardPassFailed;
    }

    // forward TOPP-RA pass
    auto forwardResult = computeForwardPass(constraintSamples, segmentConstraints, *intervals, startingParameterSpeed);
    if (!forwardResult) {
        return PlanningError::ForwardPassFailed;
    }

    // arrival time at every sample
    auto plannedTimeLaw = ParameterTimeLaw::create(constraintSamples, std::move(*forwardResult));
    if (!plannedTimeLaw) {
        return PlanningError::TimestampCalculationFailed;
    }

    // TODO: check drive limits (TOPP-RA passes) inside each segment
    // right now we are only checking limits at the segment endpoints
    // in theory invalidities could also happen inside an interval

    // caches calcuated time law
    timeLaw = std::move(*plannedTimeLaw);
    return std::nullopt;
}

