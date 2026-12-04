#include "pathConstraints.h"
#include "TVLQR/robotModel.h"
#include <algorithm>
#include <cmath>

// constraints for one u value
static std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const DrivePathVoltageCoefficients& voltageCoefficients, 
    double pathSpeedEstimate, const WheelPathCoefficients* previousCoefficients = nullptr, const WheelPathCoefficients* nextCoefficients = nullptr) {
    constexpr double coefficientEpsilon = 1e-9;
    constexpr double minimumTangentFraction = 0.02;
    const bool useVoltageModel = pathSpeedEstimate >= 0.0;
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

        // finds the maximum allowed wheel speed 
        double maximumSpeed = static_cast<double>(wheel.maxSpeed);

        if (!useVoltageModel) {
            const double voltageLimitedSpeed = availableVoltage * speedVoltageFraction / wheel.kV;
            maximumSpeed = std::min(maximumSpeed, voltageLimitedSpeed);
        }

        // speed magnitude limit
        constraints.push_back({0.0, c * c, maximumSpeed * maximumSpeed});

        // determines wheel direction change between two samples
        const auto reversesDirection = [&](const WheelPathCoefficients* neighbor) {
            if (neighbor == nullptr) {
                return false;
            }

            const double neighborC = neighbor->speedCoefficient[i];
            return (c > 0.0 && neighborC < 0.0) || (c < 0.0 && neighborC > 0.0);
        };

        // determine acceleration direction
        if (c != 0.0 && !reversesDirection(previousCoefficients) && !reversesDirection(nextCoefficients)) {
            const double direction = (c > 0.0) ? 1.0 : -1.0;

            // upper acceleration limit
            constraints.push_back({direction * c, direction * cPrime, wheel.maxAcceleration});

            // lower acceleration limit
            constraints.push_back({-direction * c, -direction * cPrime, -wheel.minAcceleration});
        } else {
            const double limit = std::min(static_cast<double>(wheel.maxAcceleration), -static_cast<double>(wheel.minAcceleration));
            constraints.push_back({c, cPrime, limit}); // upper 
            constraints.push_back({-c, -cPrime, limit}); // lower
        }

        // acceleration-voltage limits when there is no previous speed estimate 
        if (!useVoltageModel) {
            const double accelerationVoltage = availableVoltage * (1.0 - speedVoltageFraction);
            
            // upper acceleration-voltage limit
            constraints.push_back({voltageA, voltageB, accelerationVoltage});

            // lower acceleration-voltage limit
            constraints.push_back({-voltageA, -voltageB, accelerationVoltage});
        
            continue;
        }

        // acceleration-voltage limits when wheel's planned speed is essentially zero
        const double absC = std::abs(c);

        if (absC < coefficientEpsilon) {
            // upper acceleration-voltage limit
            constraints.push_back({voltageA, voltageB, availableVoltage});
           
            // lower acceleration-voltage limit
            constraints.push_back({-voltageA, -voltageB, availableVoltage});

            continue;
        }

        // driving and braking voltage constraints
        const double sigma = (c > 0.0) ? 1.0 : -1.0;
        const double maxPathSpeed = maximumSpeed / absC;
        const double s0 = std::clamp(pathSpeedEstimate, minimumTangentFraction * maxPathSpeed, maxPathSpeed);

        // driving constraint
        constraints.push_back({sigma * voltageA, sigma * voltageB + wheel.kV * absC / (2.0 * s0), availableVoltage - wheel.kV * absC * s0 / 2.0});

        // braking constraint
        constraints.push_back({-sigma * voltageA, -sigma * voltageB - wheel.kV * absC / maxPathSpeed, planningVoltage});    
    }

    // squared parameter speed cannot be negative
    constraints.push_back({0.0f, -1.0f, 0.0f});

    return constraints;
}

// constraints for each sampled u value along spline
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics, const PreparedSpline& spline, 
    const HeadingSettings& headingSettings, int sampleCount, const std::vector<double>* pathSpeedEstimates) { 
    std::vector<PathConstraintSample> samples;
    samples.reserve(sampleCount);
    std::vector<WheelPathCoefficients> wheelCoefficients;
    std::vector<DrivePathVoltageCoefficients> driveVoltageCoefficients;
    wheelCoefficients.reserve(sampleCount);
    driveVoltageCoefficients.reserve(sampleCount);

    // assume sampleCount >= 2
    for (int i = 0; i < sampleCount; i++) {
        const float u = static_cast<float>(i) / static_cast<float>(sampleCount - 1);
        const EvaluatedPathing sample = evaluatePathing(spline, u, headingSettings);
        
        // calculates and stores coefficients
        wheelCoefficients.push_back(calculateWheelPathCoefficients(kinematics, sample));
        driveVoltageCoefficients.push_back(calculateDrivePathVoltageCoefficients(dynamics, sample));
    }

    // builds constraints 
    for(int i = 0; i < sampleCount; i++) {
        const float u = static_cast<float>(i) / static_cast<float>(sampleCount - 1);
        const auto* previous = (i > 0) ? &wheelCoefficients[i - 1] : nullptr;
        const auto* next = (i + 1 < sampleCount) ? &wheelCoefficients[i + 1] : nullptr;

        // using previous planned speed if available to edit the voltage split
        double speedEstimate = -1.0; // no estimate
        if (pathSpeedEstimates != nullptr && static_cast<std::size_t>(i) < pathSpeedEstimates->size()) {
            speedEstimate = (*pathSpeedEstimates)[i];
        }

        samples.push_back({u, calculatePathConstraints(settings, wheelCoefficients[i], driveVoltageCoefficients[i], speedEstimate, previous, next)});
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
