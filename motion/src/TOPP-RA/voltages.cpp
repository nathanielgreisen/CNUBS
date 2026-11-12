#include "voltages.h"
#include <cmath>

// returns an array of all 8 motor voltages per single interval
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState) {
    // validate inputs 
    if (!std::isfinite(parameterState.speed) || parameterState.speed < 0.0 || !std::isfinite(parameterState.acceleration) || !std::isfinite(settings.maximumVoltage) || settings.maximumVoltage <= 0.0) {
        return std::nullopt;
    }

    const double squaredParameterSpeed = parameterState.speed * parameterState.speed;

    if (!std::isfinite(squaredParameterSpeed)) {
        return std::nullopt;
    }

    std::array<double, 8> voltages{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];

        // validate feedforward coefficients
        if (!std::isfinite(wheel.kS) || wheel.kS < 0.0 || !std::isfinite(wheel.kV) || wheel.kV <= 0.0 || !std::isfinite(wheel.kA) || wheel.kA < 0.0) {
            return std::nullopt;
        }

        const double c = coefficients.speedCoefficient[i];
        const double cPrime = coefficients.speedCoefficientDerivative[i];

        if (!std::isfinite(c) || !std::isfinite(cPrime)) {
            return std::nullopt;
        }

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

        if (!std::isfinite(wheelSpeed) || !std::isfinite(wheelAcceleration) || !std::isfinite(voltage) || std::abs(voltage) > settings.maximumVoltage) {
            return std::nullopt;
        }

        voltages[i] = voltage;
    }

    return voltages;
}
