#include "pathConstraints.h"
#include <algorithm>
#include <array>
#include <cmath>

// constraints for one u value
// form of each rule: accelerationCoefficient * u'' + squaredSpeedCoefficient * (u')^2 <= upperBound
//
// Full motor voltage model per wheel: V = kS*sign(c) + kV*c*u' + kA*(c*u'' + c'*u'^2), |V| <= Vmax.
// The kV term depends on u' = sqrt(x), which is not linear in x = u'^2 (and the true limit is not
// convex in (u'', x)), so it is bounded with one line per sample:
//   driving side: sqrt(x) <= s0/2 + x/(2*s0), a tangent at the estimated path speed s0
//   braking side: sqrt(x) >= x / sMax, a chord that holds while the speed limit holds
// Both lines are conservative, so every plan stays inside the real voltage limit. The tangent is
// tightest at s0, so planTimeLaw re-plans with s0 taken from the previous plan's speeds.
//
// pathSpeedEstimate < 0 means no estimate yet: fall back to a fixed speed/acceleration voltage split.
static std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients, double pathSpeedEstimate) {
    constexpr double coefficientEpsilon = 1e-9;
    constexpr double minimumTangentFraction = 0.02; // tangent point never below 2% of max wheel speed
    constexpr double speedVoltageFraction = 0.75;   // only used for the first (split) pass

    std::vector<LinearPathConstraint> constraints;
    constraints.reserve(settings.wheels.size() * 5 + 1);
    const double planningVoltage = settings.maximumVoltage * 0.99;
    const bool useVoltageModel = pathSpeedEstimate >= 0.0;

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const double c = coefficients.speedCoefficient[i];
        const double cPrime = coefficients.speedCoefficientDerivative[i];
        const double availableVoltage = planningVoltage - wheel.kS;

        // accounts if friction alone exceeds voltage limit
        if (availableVoltage < 0.0) {
            return {{0.0, 0.0, -1.0}};
        }

        double maximumSpeed = static_cast<double>(wheel.maxSpeed);
        if (!useVoltageModel) {
            maximumSpeed = std::min(maximumSpeed, availableVoltage * speedVoltageFraction / wheel.kV);
        }

        // speed magnitude limit
        constraints.push_back({0.0, c * c, maximumSpeed * maximumSpeed});

        // upper acceleration limit
        constraints.push_back({c, cPrime, wheel.maxAcceleration});

        // lower acceleration limit
        constraints.push_back({-c, -cPrime, -wheel.minAcceleration});

        const double absC = std::abs(c);

        // first pass: fixed voltage split (previous behavior)
        if (!useVoltageModel) {
            const double accelerationVoltage = availableVoltage * (1.0 - speedVoltageFraction);
            constraints.push_back({ wheel.kA * c,  wheel.kA * cPrime, accelerationVoltage});
            constraints.push_back({-wheel.kA * c, -wheel.kA * cPrime, accelerationVoltage});
            continue;
        }

        // wheel is not moving along the path here: no kV term, only kS and kA
        if (absC < coefficientEpsilon) {
            constraints.push_back({ wheel.kA * c,  wheel.kA * cPrime, availableVoltage});
            constraints.push_back({-wheel.kA * c, -wheel.kA * cPrime, availableVoltage});
            continue;
        }

        const double sigma = (c > 0.0) ? 1.0 : -1.0;
        const double maxPathSpeed = maximumSpeed / absC; // largest u' this wheel allows
        const double s0 = std::clamp(pathSpeedEstimate, minimumTangentFraction * maxPathSpeed, maxPathSpeed);

        // driving side: kS + kV*|c|*s + kA*sigma*(c*u'' + c'*x) <= V, using s <= s0/2 + x/(2*s0)
        constraints.push_back({
            wheel.kA * absC,
            wheel.kA * sigma * cPrime + wheel.kV * absC / (2.0 * s0),
            availableVoltage - wheel.kV * absC * s0 / 2.0
        });

        // braking side: -kA*sigma*(c*u'' + c'*x) - kV*|c|*s <= V, using s >= x / maxPathSpeed
        // help from kS is ignored here to stay conservative near direction changes
        constraints.push_back({
            -wheel.kA * absC,
            -wheel.kA * sigma * cPrime - wheel.kV * absC / maxPathSpeed,
            planningVoltage
        });
    }

    // squared parameter speed cannot be negative
    constraints.push_back({0.0, -1.0, 0.0});

    return constraints;
}

// constraints for each sampled u value along spline
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const std::array<WheelKinematics, 8>& kinematics, const PreparedSpline& spline, const HeadingSettings& headingSettings, int sampleCount, const std::vector<double>* pathSpeedEstimates) {
    std::vector<PathConstraintSample> samples;
    samples.reserve(sampleCount);

    // assume sampleCount >= 2
    for (int i = 0; i < sampleCount; i++) {
        const float u = static_cast<float>(i) / static_cast<float>(sampleCount - 1);
        const EvaluatedPathing sample = evaluatePathing(spline, u, headingSettings);
        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(kinematics, sample);

        // estimated path speed at this sample from the previous plan, or -1 for the first pass
        double speedEstimate = -1.0;
        if (pathSpeedEstimates != nullptr && static_cast<std::size_t>(i) < pathSpeedEstimates->size()) {
            speedEstimate = (*pathSpeedEstimates)[i];
        }

        samples.push_back({u, calculatePathConstraints(settings, coefficients, speedEstimate)});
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
