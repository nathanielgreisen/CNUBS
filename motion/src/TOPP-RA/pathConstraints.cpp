#include "pathConstraints.h"
#include "TVLQR/robotModel.h"
#include <algorithm>

// constraints for one u value
static std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const DrivePathVoltageCoefficients& voltageCoefficients) {
    std::vector<LinearPathConstraint> constraints;

    // five inequalities per wheel plus z >= 0
    constraints.reserve(settings.wheels.size() * 5 + 1);
    const double planningVoltage = settings.maximumVoltage * 0.99;
    constexpr double speedVoltageFraction = 0.75;

    // inequality rules 
    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const double c = coefficients.speedCoefficient[i];
        const double cPrime = coefficients.speedCoefficientDerivative[i];
        const double voltageA = voltageCoefficients.accelerationCoefficient[i];
        const double voltageB = voltageCoefficients.squaredSpeedCoefficient[i];
        const double availableVoltage = planningVoltage - wheel.kS;

        // accounts if friction alone exceeds voltage limit
        if (availableVoltage < 0.0) {
            return {{0.0, 0.0, -1.0}};
        }

        const double speedVoltage = availableVoltage * speedVoltageFraction;
        const double accelerationVoltage = availableVoltage - speedVoltage;
        const double voltageLimitedSpeed = speedVoltage / wheel.kV;
        const double maximumSpeed = std::min(static_cast<double>(wheel.maxSpeed), voltageLimitedSpeed);

        // speed magnitude limit
        constraints.push_back({0.0, c * c, maximumSpeed * maximumSpeed});

        // upper acceleration limit
        constraints.push_back({c, cPrime, wheel.maxAcceleration});

        // lower acceleration limit
        constraints.push_back({-c, -cPrime, -wheel.minAcceleration});

        // upper acceleration-voltage limit
        constraints.push_back({voltageA, voltageB, accelerationVoltage});

        // lower acceleration-voltage limit
        constraints.push_back({-voltageA, -voltageB, accelerationVoltage});
    }

    // squared parameter speed cannot be negative
    constraints.push_back({0.0f, -1.0f, 0.0f});

    return constraints;
}

// constraints for each sampled u value along spline
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics,  const PreparedDriveDynamics& dynamics, const PreparedSpline& spline, const HeadingSettings& headingSettings, int sampleCount) {
    std::vector<PathConstraintSample> samples;
    samples.reserve(sampleCount);

    // assume sampleCount >= 2
    for (int i = 0; i < sampleCount; i++) {
        const float u = static_cast<float>(i) / static_cast<float>(sampleCount - 1);
        const EvaluatedPathing sample = evaluatePathing(spline, u, headingSettings);
        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);
        const DrivePathVoltageCoefficients voltageCoefficients = calculateDrivePathVoltageCoefficients(dynamics, sample);

        samples.push_back({u, calculatePathConstraints(settings, coefficients, voltageCoefficients)});
    }

    return samples;
}

// creates constraints for both endpoints of a segment that both TOPP-RA passes must satisfy
std::vector<LinearPathConstraint> calculateSegmentConstraints(const PathConstraintSample& current, const PathConstraintSample& next) {
    const double deltaU = static_cast<double>(next.u) - static_cast<double>(current.u);

    // define current endpoint constraints
    std::vector<LinearPathConstraint> constraints;
    constraints.reserve(current.constraints.size() + next.constraints.size());
    constraints.insert(constraints.end(), current.constraints.begin(), current.constraints.end());

    // append the next-point constraints
    for (const LinearPathConstraint& rule : next.constraints) {
        constraints.push_back({ rule.accelerationCoefficient + 2.0 * deltaU * rule.squaredSpeedCoefficient, rule.squaredSpeedCoefficient, rule.upperBound});
    }

    return constraints;
}
