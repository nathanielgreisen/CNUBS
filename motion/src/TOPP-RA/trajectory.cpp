#include "trajectory.h"
#include "timeParameterization.h"
#include "TVLQR/robotModel.h"
#include "TVLQR/TVLQR.h"
#include "passes.h"
#include <cmath>
#include <optional>
#include <vector>
#include <utility>
#include <limits>
#include <algorithm>

namespace {
    using TimeLawResult = std::variant<ParameterTimeLaw, PlanningError>;
    using TrajectoryTableResult = std::variant<std::vector<TrajectoryReferenceSample>, PlanningError>;
    std::vector<TrajectoryReferenceSample> activeSamples;
    
    // stores the spline and heading settings
    struct ActivePath {
        PreparedSpline spline;
        PreparedHeadingProfile heading;
    };
    std::optional<ActivePath> activePath;

    // returns an array of all 8 motor voltages at one instant
    std::variant<std::array<double, 8>, PlanningError> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const DrivePathVoltageCoefficients& voltageCoefficients, const ParameterState& parameterState) {
        const double squaredParameterSpeed = parameterState.speed * parameterState.speed;
        std::array<double, 8> voltages{};

        for (std::size_t i = 0; i < settings.wheels.size(); i++) {
            const WheelSettings& wheel = settings.wheels[i];
            const double c = coefficients.speedCoefficient[i];
            const double wheelSpeed = c * parameterState.speed;

            // estimate voltage needed for the planned wheel motion
            const double accelerationVoltage = voltageCoefficients.accelerationCoefficient[i] * parameterState.acceleration + voltageCoefficients.squaredSpeedCoefficient[i] * squaredParameterSpeed;
            const double frictionCompensation = evaluateWheelFriction(wheel, wheelSpeed).voltage;
            const double voltage = wheel.kV * wheelSpeed + frictionCompensation + accelerationVoltage; 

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

    // returns a complete trajectory at the requested sampling period
    TrajectoryTableResult buildTrajectoryTable(const PreparedSpline& spline, const PreparedHeadingProfile& headingSettings, const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics,
        const PreparedDriveDynamics& dynamics, const ParameterTimeLaw& timeLaw, std::uint32_t samplePeriodMs) {
        const double durationMs = timeLaw.duration();

        // check the duration fits with the exported integer type
        if (durationMs > std::numeric_limits<std::uint32_t>::max()) {
            return PlanningError::InvalidDuration;
        }

        // positive durations are rounded to whole milliseconds
        const std::uint32_t finalTimeMs = static_cast<std::uint32_t>(std::round(durationMs));
        std::vector<TrajectoryReferenceSample> table;
        const std::uint64_t regularSampleCount = (static_cast<std::uint64_t>(finalTimeMs) + samplePeriodMs - 1) / samplePeriodMs;
        table.reserve(static_cast<std::size_t>(regularSampleCount + 1));

        // helper function to calculate and append one complete reference row
        auto appendSample = [&](double timeMs, std::uint32_t timestampMs) -> std::optional<PlanningError> {
            const auto parameterState = timeLaw.evaluate(timeMs);
            if (!parameterState) {
                return PlanningError::TimeLawEvaluationFailed;
            }

            const EvaluatedPathing sample = evaluatePathing(spline, parameterState->u, headingSettings);
            const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);
            const DrivePathVoltageCoefficients voltageCoefficients = calculateDrivePathVoltageCoefficients(dynamics, sample);
            const auto voltages = calculateVoltages(settings, coefficients, voltageCoefficients, *parameterState);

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
                    static_cast<float>(sample.headingFirstDerivative * parameterState->speed)
                }, {}
            };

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

    // checks electrical constraints at one instant of a planned trajectory
    std::optional<PlanningError> checkElectricalLimits(const DriveSettings& settings, const std::array<float, 8>& speedCoefficients, double pathSpeed, const std::array<double, 8>& voltages) {
        double motorPower = 0.0;

        // checks for each of the eight motors
        for (std::size_t i = 0; i < voltages.size(); i++) {
            const auto& wheel = settings.wheels[i];
            const double voltage = voltages[i];
            const double wheelSpeed = speedCoefficients[i] * pathSpeed;
            const double current = (voltage - wheel.backEmf * wheelSpeed) / wheel.resistance;

            if (std::abs(voltage) > settings.maximumVoltage) {
                return PlanningError::VoltageLimitExceeded;
            }
            if (std::abs(current) > wheel.maximumCurrent) {
                return PlanningError::MotorCurrentLimitExceeded;
            }

            motorPower += std::max(0.0, voltage * current);
        }

        const double batteryCurrent = settings.auxiliaryCurrent + motorPower / (settings.batteryVoltage * settings.motorDriverEfficiency);

        if (batteryCurrent > settings.maximumBatteryCurrent) {
            return PlanningError::BatteryCurrentLimitExceeded;
        }
        return std::nullopt;
    }

    // checks the entire planned trajectory for electrical limit violations
    std::optional<PlanningError> checkElectricalTrajectory(const PreparedSpline& spline, const PreparedHeadingProfile& heading, const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics,
        const PreparedDriveDynamics& dynamics, const ParameterTimeLaw& timeLaw, const std::vector<TrajectoryReferenceSample>& rows, std::uint32_t samplePeriodMs) {
        const auto checkAt = [&](double time, std::size_t heldIndex)->std::optional<PlanningError> {
            const auto state = timeLaw.evaluate(time);
            // check validity
            if (!state) {
                return PlanningError::TimeLawEvaluationFailed;
            }

            const auto path = evaluatePathing(spline, state->u, heading);
            const auto wheels = calculateWheelPathCoefficients(kinematics, path);
            const auto feedforward = calculateDrivePathVoltageCoefficients(dynamics, path);
            const auto voltage = calculateVoltages(settings, wheels, feedforward, *state);

            if (const auto* error = std::get_if<PlanningError>(&voltage)) {
                return *error;
            }
            if (const auto error = checkElectricalLimits(settings, wheels.speedCoefficient, state->speed, std::get<std::array<double, 8>>(voltage))) {
                return error;
            }

            // creates temporary storage for the eight motor voltages for limit validation
            std::array<double, 8> heldVoltage;
            for (std::size_t i = 0; i < heldVoltage.size(); ++i) {
                // Match the frontend's three-decimal rounding and TRJ1's float storage.
                heldVoltage[i] = static_cast<float>(
                    std::nearbyint(rows[heldIndex].nominal_voltage[i] * 1000.0) / 1000.0);
            }

            return checkElectricalLimits(settings, wheels.speedCoefficient, state->speed, heldVoltage);
        };

        const auto checkSample = [&](double time) {
            const auto heldIndex = std::min(
                static_cast<std::size_t>(time / samplePeriodMs), rows.size() - 1);
            return checkAt(time, heldIndex);
        };

        // checks for electrical violations in each TOPP-RA timing segment 
        const auto& times = timeLaw.breakPoints();
        constexpr double checkPeriodMs = 0.5;
        for (std::size_t i = 1; i < times.size(); ++i) {
            const double start = times[i - 1];
            const double end = times[i];
            const auto count = static_cast<std::size_t>(std::ceil((end - start) / checkPeriodMs));
            
            for (std::size_t j = 0; j < count; j++) {
                const double time = start + (end - start) * (static_cast<double>(j) / count);
                
                if (const auto error = checkSample(time)) {
                    return error;
                }
            }
            
            if (const auto error = checkSample(std::nextafter(end, start))) {
                return error;
            }
        }

        // checks each playback command change 
        for (std::size_t i = 1; i < rows.size(); ++i) {
            const double time = std::min(static_cast<double>(i) * samplePeriodMs, timeLaw.duration());
            
            if (const auto error = checkAt(std::nextafter(time, 0.0), i - 1)) {
                return error;
            }

            if (const auto error = checkAt(time, i)) {
                return error;
            }
        }
        
        return std::nullopt;
    }

    // holds the time law and the squared parameter speeds
    struct PlanPass {
        ParameterTimeLaw timeLaw;
        std::vector<double> squaredSpeeds;
    };
    using PlanPassResult = std::variant<PlanPass, PlanningError>;

    // runs TOPP-RA and the calculated time law
    PlanPassResult planPass(const PreparedSpline& spline, const PreparedHeadingProfile& headingSettings, const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics,
        const PreparedDriveDynamics& dynamics, int constraintSampleCount, double startingParameterSpeed, double endingParameterSpeed, const std::vector<double>* pathSpeedEstimates) {
        // wheel constraints along the spline
        auto constraintSamples = samplePathConstraints(settings, kinematics, dynamics, spline, headingSettings, constraintSampleCount, pathSpeedEstimates);
        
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
        std::vector<double> squaredSpeeds = *forwardResult;
        auto plannedTimeLaw = ParameterTimeLaw::create(constraintSamples, std::move(*forwardResult));
        if (!plannedTimeLaw) {
            return PlanningError::TimestampCalculationFailed;
        }

        // TODO: check drive limits (TOPP-RA passes) inside each segment
        // right now we are only checking limits at the segment endpoints
        // in theory invalidities could also happen inside an interval

        return PlanPass{std::move(*plannedTimeLaw), std::move(squaredSpeeds)};
    }

    // helper method that determines when to run TOPP-RA for improving timing 
    TimeLawResult planTimeLaw(const PreparedSpline& spline, const PreparedHeadingProfile& headingSettings, const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics,
        const PreparedDriveDynamics& dynamics, int constraintSampleCount, double startingParameterSpeed, double endingParameterSpeed) {
        constexpr int maximumRefinements = 8;
        constexpr double convergenceFraction = 0.002;

        // runs the first complete planning round 
        auto firstPass = planPass(spline, headingSettings, settings, kinematics, dynamics, constraintSampleCount, startingParameterSpeed, endingParameterSpeed, nullptr);

        // check first pass errors
        if (const auto* error = std::get_if<PlanningError>(&firstPass)) {
            return *error;
        }

        // stores the best run (begins with the firstPass until another round is found that is better)
        PlanPass best = std::move(std::get<PlanPass>(firstPass));

        // runs up to eight attempts to improve the current best plan
        for (int refinement = 0; refinement < maximumRefinements; refinement++) {
            std::vector<double> speedEstimates(best.squaredSpeeds.size());

            // converts saved squared parameter speed into a parameter speed
            for (std::size_t i = 0; i < speedEstimates.size(); i++) {
                speedEstimates[i] = std::sqrt(std::max(0.0, best.squaredSpeeds[i]));
            }

            // runs next pass based on the updated speed estimates 
            auto nextPass = planPass(spline, headingSettings, settings, kinematics, dynamics, constraintSampleCount, startingParameterSpeed, endingParameterSpeed, &speedEstimates);

            // check next pass errors
            if (std::holds_alternative<PlanningError>(nextPass)) {
                break;
            }

            // accesses new plan and saves both plans durations for comparison 
            PlanPass& candidate = std::get<PlanPass>(nextPass);
            const double previousDuration = best.timeLaw.duration();
            const double candidateDuration = candidate.timeLaw.duration();

            // determines if the new plan takes same or longer than the best plan so far
            if (candidateDuration >= previousDuration) {
                break;
            }

            // updates best with the fastest candidate
            best = std::move(candidate);
            
            // stops refinement when the latest improvement is smaller 0.2% of the previous duration
            if (previousDuration - candidateDuration < convergenceFraction * previousDuration) {
                break;
            }
        }

        // returns the best plan
        return std::move(best.timeLaw);
    }

    // prepares the samples
    PrepareSamplesResult prepareSamplesForPath(const PreparedSpline& spline, const PreparedHeadingProfile& headingSettings, const RobotConfig& config, std::uint32_t samplePeriodMs,
        int constraintSampleCount, double startingParameterSpeed, double endingParameterSpeed) {
        const auto& settings = config.drive;

        // clear any previously prepared samples
        activeSamples.clear();

        // check input validity
        if (samplePeriodMs == 0) {
            return PlanningError::InvalidSamplePeriod;
        }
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

        const auto kinematics = prepareDriveKinematics(settings);
        const auto dynamics = prepareDriveDynamics(settings, kinematics, config.model);

        // check dynamics validity
        if (!dynamics) {
            return PlanningError::DriveDynamicsPreparationFailed;
        }

        auto plan = planTimeLaw(spline, headingSettings, settings, kinematics, *dynamics, constraintSampleCount, startingParameterSpeed, endingParameterSpeed);

        // return error type is applicable
        if (const auto* error = std::get_if<PlanningError>(&plan)) {
            return *error;
        }

        auto& timeLaw = std::get<ParameterTimeLaw>(plan);
        std::vector<TrajectoryReferenceSample> samples;
        constexpr int maximumRetimingAttempts = 30;

        // rebuilds trajectory at a slower pace if the electrical limits fail
        for (int attempt = 0; attempt <= maximumRetimingAttempts; attempt++) {
            auto table = buildTrajectoryTable(spline, headingSettings, settings, kinematics, *dynamics, timeLaw, samplePeriodMs);
            std::optional<PlanningError> error;

            // return error type from the built table is applicable 
            if (const auto* tableError = std::get_if<PlanningError>(&table)) {
                error = *tableError;
            } else {
                auto& rows = std::get<std::vector<TrajectoryReferenceSample>>(table);
                error = checkElectricalTrajectory(spline, headingSettings, settings, kinematics, *dynamics, timeLaw, rows, samplePeriodMs);

                // check validity
                if (!error) {
                    samples = std::move(rows);
                    break;
                }
            }

            const bool electricalLimit = *error == PlanningError::VoltageLimitExceeded || *error == PlanningError::MotorCurrentLimitExceeded || *error == PlanningError::BatteryCurrentLimitExceeded;

            // check electrical validity
            if (!electricalLimit || attempt == maximumRetimingAttempts ||
                startingParameterSpeed != 0.0 || endingParameterSpeed != 0.0) {
                return *error;
            }

            // TODO: I don't know if this is the best way to do this
            // slows down trajectory by 2%
            timeLaw.slowDown(1.02); 
        }

        const auto prepared = prepareLinearization(settings, kinematics, *dynamics);
        std::vector<TVLQRInterval> intervals;
        intervals.reserve(samples.size() - 1);

        // builds the TVLQR model for TOPP-RA's interval
        for (std::size_t i = 0; i + 1 < samples.size(); i++) {
            const auto& sample = samples[i];
            const double endTimeMs = (i + 2 == samples.size()) ? timeLaw.duration() : static_cast<double>(samples[i + 1].time_ms);
            const double dt = (endTimeMs - sample.time_ms) / 1000.0;

            // check TVLQR validity
            if (!std::isfinite(dt) || dt <= 0.0) {
                return PlanningError::TVLQRPreparationFailed;
            }

            const auto continuous = linearizeRobotModel(sample.nominal_state, sample.nominal_voltage, settings, kinematics, *dynamics, prepared);
            intervals.push_back({discretizeRobotModel(continuous, dt), dt});
        }

        const auto gains = calculateTVLQRGains(intervals, TVLQRWeights{});
        
        // check that TVLQR gains exist
        if (!gains) {
            return PlanningError::TVLQRGainsDoNotExist;
        }

        // places the TVLQR gain and correction cost into the samples returned to the frontend
        for (std::size_t i = 0; i <gains->size(); i++) {
            auto& gain = samples[i].feedbackGain.emplace();
            auto& cost = samples[i].correctionCost.emplace();

            for (int motor = 0; motor < 8; motor++) {
                for (int state = 0; state < 6; state++) {
                    gain[motor][state] = (*gains)[i].gain(motor, state);
                }

                // correction cost
                for (int otherMotor = 0; otherMotor < 8; otherMotor++) {
                    cost[motor][otherMotor] = (*gains)[i].correctionCost(motor, otherMotor);
                }
            }
        }
        
        activeSamples = std::move(samples);
        return activeSamples.size();
    }
} // namespace

// prepares and stores the heading ranges with their spline
void setActivePath(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& ranges) {
    activePath = ActivePath{spline, prepareHeadingProfile(spline, ranges)};
    activeSamples.clear();
}

// treats a single heading setting as one range covering the whole spline
void setActivePath(const PreparedSpline& spline, const HeadingSettings& heading) {
    const HeadingRangeMode mode = std::visit(
        [](const auto& value) -> HeadingRangeMode { return value; },
        heading
    );

    setActivePath(spline, std::vector<HeadingRangeSetting>{{1.0, mode}});
}

// TODO: this is not needed once Nathan implements the two-robot model in the frontend
PrepareSamplesResult prepareSamples(std::uint32_t samplePeriodMs) {
    return prepareSamples(samplePeriodMs, makeDefaultRobotConfig());
}

// starts TOPP-RA computations and passes data to helper function to find the final sample count (PASSED to frontend)
PrepareSamplesResult prepareSamples(std::uint32_t samplePeriodMs, const RobotConfig& config) {    
    if (!activePath) {
        return PlanningError::NoActivePath;
    }

    return prepareSamplesForPath(
        activePath->spline,
        activePath->heading,
        config,
        samplePeriodMs,
        201, // constraint sample count
        0.0, // starting parameter speed
        0.0  // ending parameter speed
    );
}

// returns single prepared sample by index (PASSED to frontend)
TrajectoryReferenceSample getSample(std::size_t index) {
    return activeSamples.at(index);
}
