#include "timeParameterization.h"
#include <algorithm>
#include <cmath>
#include <limits>

std::optional<SquaredSpeedInterval> calculateBackwardInterval(const std::vector<LinearPathConstraint>& constraints, double deltaU, const SquaredSpeedInterval& nextInterval) {
    std::vector<LinearPathConstraint> rules = constraints;
    rules.reserve(constraints.size() + 2);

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