#include "pathConstraints.h"

// constraints for one u value
std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients) {
    std::vector<LinearPathConstraint> constraints;

    // three inequalities per wheel plus z >= 0
    constraints.reserve(settings.wheels.size() * 3 + 1);

    // inequality rules 
    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const float c = coefficients.speedCoefficient[i];
        const float cPrime = coefficients.speedCoefficientDerivative[i];
    
        // speed magnitude limit
        constraints.push_back({0.0f, c * c, wheel.maxSpeed * wheel.maxSpeed});

        // upper acceleration limit
        constraints.push_back({c, cPrime, wheel.maxAcceleration});

        // lower acceleration limit
        constraints.push_back({-c, -cPrime, -wheel.minAcceleration});
    }

    // squared parameter speed cannot be negative
    constraints.push_back({0.0f, -1.0f, 0.0f});

    return constraints;
}

// constraints for each sampled u value along spline
std::vector<PathConstraintSample> samplePathConstraints(const DriveSettings& settings, const PreparedSpline& spline, const HeadingSettings& headingSettings, int sampleCount) {

    std::vector<PathConstraintSample> samples;
    samples.reserve(sampleCount);
    const int maxOrder = std::holds_alternative<TangentHeadingSetting>(headingSettings) ? 3 : 2;

    // assume sampleCount >= 2
    for (int i = 0; i < sampleCount; i++) {
        const float u = static_cast<float>(i) / static_cast<float>(sampleCount - 1);
        const EvaluatedSpline sample = evaluateSpline(spline, u, maxOrder);
        const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(settings, sample, headingSettings);

        samples.push_back({u, calculatePathConstraints(settings, coefficients)});
    }

    return samples;
}
