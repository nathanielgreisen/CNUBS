#include "trajectoryTable.h"
#include <cmath>
#include <cstddef>
#include <limits>

std::optional<std::vector<TrajectoryReferenceSample>> buildTrajectoryTable(const TrajectoryPlan& plan, const DriveSettings& settings, std::uint32_t samplePeriodUs) {
    // check validity
    if (samplePeriodUs == 0 || plan.timestamps.size() < 2 || plan.timestamps.front() != 0.0) {
        return std::nullopt;
    }

    const double duration = plan.timestamps.back();
    const double durationUs = duration * 1000000.0;

    // check that duration fits within exported timestamp format
    if (!std::isfinite(durationUs) || durationUs <= 0.0 || durationUs > std::numeric_limits<std::uint32_t>::max()) {
        return std::nullopt;
    }

    const std::uint32_t finalTimeUs = static_cast<std::uint32_t>(std::llround(durationUs));

    if (finalTimeUs == 0) {
        return std::nullopt;
    }

    std::vector<TrajectoryReferenceSample> table;
    const int maxOrder = requiredWheelDerivativeOrder(plan.headingSettings);
    const bool needsHeadingUnwrap = std::holds_alternative<TangentHeadingSetting>(plan.headingSettings) || std::holds_alternative<LockHeadingSetting>(plan.headingSettings);

    // helper function to calculate and append one complete reference row
    auto appendSample = [&](double time, std::uint32_t timeUs) -> bool {
        const auto parameterState = evaluateParameterState(plan.samples, plan.forwardResult, plan.timestamps, time);
        if (!parameterState) {
            return false;
        }

        const EvaluatedSpline sample = evaluateSpline(plan.spline, static_cast<float>(parameterState->u), maxOrder);
        const auto robotState = evaluateTrajectoryState(sample, plan.headingSettings, *parameterState);

        if (!robotState) {
            return false;
        }

        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(settings, sample, plan.headingSettings);
        const auto voltages = calculateVoltages(settings, coefficients, *parameterState);

        if (!voltages) {
            return false;
        }

        TrajectoryReferenceSample row{timeUs,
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
            row.state[2] = unwrapHeading(row.state[2], table.back().state[2]);
        }

        for (std::size_t i = 0; i < voltages->size(); i++) {
            row.nominal_voltage[i] = static_cast<float>((*voltages)[i]);
        }

        // check validation
        for (float value : row.state) {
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

    // generate regular timestamps
    for (std::uint64_t timeUs = 0; timeUs < finalTimeUs; timeUs += samplePeriodUs) {
        const double time = static_cast<double>(timeUs) / 1000000.0;

        if (!appendSample(time, static_cast<std::uint32_t>(timeUs))) {
            return std::nullopt;
        }
    }

    if (!appendSample(duration, finalTimeUs)) {
        return std::nullopt;
    }

    return table; 
}
