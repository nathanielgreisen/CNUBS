#include "pathConstraints.h"

std::vector<LinearPathConstraint> calculatePathConstraints(const DriveSettings& settings, const WheelPathCoefficients& coefficients) {
    std::vector<LinearPathConstraint> constraints;

    // three inequalities per wheel plus z >= 0
    constraints.reserve(settings.wheels.size() * 3 + 1);

    // inequalitiy rules 
    for (int i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const float c = coefficients.speedCoefficient[i];
        const float cPrime = coefficients.speedCoefficientDerivative[i];
    
        // speed magnitude limit
        constraints.push_back({0.0f, c * c, wheel.maxSpeed * wheel.maxSpeed});

        // upper accleration limit
        constraints.push_back({c, cPrime, wheel.maxAcceleration});

        // lower acceleration limit
        constraints. push_back({-c, -cPrime, -wheel.minAcceleration});
    }

    // squared parameter speed cannot be negative
    constraints.push_back({0.0f, -1.0f, 0.0f});

    return constraints;
}