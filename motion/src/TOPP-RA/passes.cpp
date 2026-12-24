#include "passes.h"
#include <algorithm>
#include <cmath>
#include <limits>

// BACKWARDS PASS
static std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval) {
    std::vector<LinearPathConstraint> rules;
    rules.reserve(constraints.size() + 2);
    rules.insert(rules.end(), constraints.begin(), constraints.end());

    // squared speed at next sample (connects current sample to next sample)
    const double accelerationFactor = 2.0 * deltaU;

    // require next speed below maximum
    if (std::isfinite(nextInterval.maximum)) {
        rules.push_back({accelerationFactor, 1.0, nextInterval.maximum});
    }

    // require next speed above minimum
    rules.push_back({-accelerationFactor, -1.0, -nextInterval.minimum});

    // begin with an unrestricted nonnegative squared speed
    SquaredSpeedInterval interval{0.0, std::numeric_limits<double>::infinity()};

    // helper for restricting squared speed using inequalities
    auto restrictSquaredSpeed = [&](double coefficient, double bound) -> bool {
        if (coefficient > 0.0) { // upper bound
            interval.maximum = std::min(interval.maximum, bound / coefficient);
        } else if (coefficient < 0.0) { // lower bound
            interval.minimum = std::max(interval.minimum, bound / coefficient);
        } else if (bound < 0.0) {
            // there is no allowed speed
            return false; // final function returns std::nullopt
        }

        return interval.minimum <= interval.maximum;
    };

    // apply rules that already depend only on z
    for (const LinearPathConstraint& rule: rules) {
        if (rule.accelerationCoefficient == 0.0) {
            if (!restrictSquaredSpeed(rule.squaredSpeedCoefficient, rule.upperBound)) {
                return std::nullopt;
            }
        }
    }

    // combine lower and upper acceleration bounds to find squared speed constraint
    for (const LinearPathConstraint& lower : rules) {
        // finds lower acceleration bound
        if (lower.accelerationCoefficient >= 0.0) {
            continue;
        }

        for (const LinearPathConstraint& upper : rules) {
            // finds upper acceleration bound
            if (upper.accelerationCoefficient <= 0.0) {
                continue;
            }

            // calculates the combination of the upper and lower bounds
            const double zCoefficient = upper.accelerationCoefficient * lower.squaredSpeedCoefficient - lower.accelerationCoefficient * upper.squaredSpeedCoefficient;
            const double bound = upper.accelerationCoefficient * lower.upperBound - lower.accelerationCoefficient * upper.upperBound;

            // apply constraint and ensure another rule does not have a stricter limit
            if (!restrictSquaredSpeed(zCoefficient, bound)) {
                return std::nullopt;
            }
        }
    }

    return interval;
}

std::optional<std::vector<SquaredSpeedInterval>> computeBackwardPass(const std::vector<PathConstraintSample>& samples, const std::vector<std::vector<LinearPathConstraint>>& segmentConstraints, double endingParameterSpeed) {
    std::vector<SquaredSpeedInterval> intervals(samples.size());

    // convert requested ending parameter speed to squared speed
    // this is used when we do not want to stop at the end of a spline (i.e. spline chaining)
    const double endingSquaredSpeed = endingParameterSpeed * endingParameterSpeed;

    // check squared speed validity
    if (!std::isfinite(endingSquaredSpeed)) {
        return std::nullopt;
    }

    const SquaredSpeedInterval requiredEndingInterval{endingSquaredSpeed, endingSquaredSpeed};

    // check requested ending speed against the final sample's rules
    const auto finalInterval = calculateBackwardInterval(samples.back().constraints, 0.0, requiredEndingInterval);

    // checks if there is no feasible result
    if (!finalInterval) {
        return std::nullopt;
    }

    intervals.back() = *finalInterval;

    // begin at the last sample and work backwards toward the first sample
    for (std::size_t nextIndex = samples.size() - 1; nextIndex > 0; nextIndex--) {
        const std::size_t currentIndex = nextIndex - 1;
        const double deltaU = static_cast<double>(samples[nextIndex].u) - static_cast<double>(samples[currentIndex].u);
        const auto& constraints = segmentConstraints[currentIndex];
        const auto currentInterval = calculateBackwardInterval(constraints, deltaU, intervals[nextIndex]);

        // checks if there is no feasible result
        if (!currentInterval) {
            return std::nullopt;
        }

        intervals[currentIndex] = *currentInterval;
    }

    return intervals;
}

// FORWARD PASS
static std::optional<double> calculateForwardAcceleration(const std::vector<LinearPathConstraint>& constraints, double deltaU, double squaredSpeed, const SquaredSpeedInterval& nextInterval) {
    const double accelerationFactor = 2.0 * deltaU;

    const double nextMinimumAcceleration = (nextInterval.minimum - squaredSpeed) / accelerationFactor;
    const double nextMaximumAcceleration = (nextInterval.maximum - squaredSpeed) / accelerationFactor;
    double pathMinimumAcceleration = -std::numeric_limits<double>::infinity();
    double pathMaximumAcceleration = std::numeric_limits<double>::infinity();

    // determines the largest permitted acceleration range
    for (const LinearPathConstraint& rule : constraints) {
        // account for tolerances
        const double speedContribution = rule.squaredSpeedCoefficient * squaredSpeed;
        const double remaining = rule.upperBound - speedContribution;
        const double ruleTolerance = 1e-12 * std::max({1.0, std::abs(rule.upperBound), std::abs(speedContribution)});

        if (rule.accelerationCoefficient > 0.0) {
            pathMaximumAcceleration = std::min(pathMaximumAcceleration, remaining / rule.accelerationCoefficient);
        } else if (rule.accelerationCoefficient < 0.0) {
            pathMinimumAcceleration = std::max(pathMinimumAcceleration, remaining / rule.accelerationCoefficient);
        } else if (remaining < -ruleTolerance) {
            // a speed constraint is violated
            return std::nullopt;
        }
    }

    const double minimumAcceleration = std::max(pathMinimumAcceleration, nextMinimumAcceleration);
    const double maximumAcceleration = std::min(pathMaximumAcceleration, nextMaximumAcceleration);
    const double accelerationTolerance = 1e-12 * std::max({1.0, std::abs(minimumAcceleration), std::abs(maximumAcceleration)});

    if (minimumAcceleration > maximumAcceleration + accelerationTolerance) {
        const double speedRoundoff = std::numeric_limits<double>::epsilon() * squaredSpeed;
        if (pathMinimumAcceleration > pathMaximumAcceleration ||
            (minimumAcceleration - maximumAcceleration) * accelerationFactor > speedRoundoff) {
            return std::nullopt;
        }
        return std::clamp(maximumAcceleration, pathMinimumAcceleration, pathMaximumAcceleration);
    }

    // there is no maximum acceleration limit to apply 
    if (!std::isfinite(maximumAcceleration)) {
        return std::nullopt;
    }

    // returns the greatest permitted acceleration parameter
    return maximumAcceleration;
}

std::optional<std::vector<double>> computeForwardPass(const std::vector<PathConstraintSample>& samples, const std::vector<std::vector<LinearPathConstraint>>& segmentConstraints, const std::vector<SquaredSpeedInterval>& intervals, double startingParameterSpeed) {
    std::vector<double> result(samples.size());
    const double startingSquaredSpeed = startingParameterSpeed * startingParameterSpeed;
    const double startingTolerance = 1e-12 * std::max(1.0, std::abs(startingSquaredSpeed));

    // check squared speed validity
    if (!std::isfinite(startingSquaredSpeed)) {
        return std::nullopt;
    }

    // check if the requested start is allowed by the first backward interval
    if (startingSquaredSpeed < intervals.front().minimum - startingTolerance || startingSquaredSpeed > intervals.front().maximum + startingTolerance) {
        return std::nullopt;
    }

    // tolerance differences
    result.front() = std::clamp(startingSquaredSpeed, intervals.front().minimum, intervals.front().maximum);

    for (std::size_t currentIndex = 0; currentIndex + 1 < samples.size(); currentIndex++) {
        const std::size_t nextIndex = currentIndex + 1;
        const double deltaU = static_cast<double>(samples[nextIndex].u) - static_cast<double>(samples[currentIndex].u);
        const double squaredSpeed = result[currentIndex];
        const auto& constraints = segmentConstraints[currentIndex];
        const auto acceleration = calculateForwardAcceleration(constraints, deltaU, squaredSpeed, intervals[nextIndex]);

        // checks if feasible finite acceleration was found
        if (!acceleration) {
            return std::nullopt;
        }

        double nextSquaredSpeed = squaredSpeed + 2.0 * deltaU * (*acceleration);
        
        // check next squared speed validity
        if (!std::isfinite(nextSquaredSpeed)) {
            return std::nullopt;
        }

        const double speedTolerance = 1e-12 * std::max(1.0, std::abs(nextSquaredSpeed));
        const SquaredSpeedInterval& nextInterval = intervals[nextIndex];

        // checks if next squared speed fits within the next allowed interval
        if (nextSquaredSpeed < nextInterval.minimum - speedTolerance || nextSquaredSpeed > nextInterval.maximum + speedTolerance) {
            return std::nullopt;
        }

        // remove tiny overshoots at interval boundaries
        nextSquaredSpeed = std::clamp(nextSquaredSpeed, nextInterval.minimum, nextInterval.maximum);

        result[nextIndex] = nextSquaredSpeed;
    }

    return result;
}
