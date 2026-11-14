#include "voltages.h"
#include <cmath>

// returns an array of all 8 motor voltages at one instant
std::optional<std::array<double, 8>> calculateVoltages(const DriveSettings& settings, const WheelPathCoefficients& coefficients, const ParameterState& parameterState) {
    const double squaredParameterSpeed = parameterState.speed * parameterState.speed;
    std::array<double, 8> voltages{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const double c = coefficients.speedCoefficient[i];
        const double cPrime = coefficients.speedCoefficientDerivative[i];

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

        if (!std::isfinite(voltage) || std::abs(voltage) > settings.maximumVoltage) {
            return std::nullopt;
        }

        voltages[i] = voltage;
    }

    return voltages;
}

// wrapper for calculating time, wheel kinematics, and voltage calculations
std::optional<std::array<double, 8>> evaluateVoltagesAtTime(const TrajectoryPlan& plan, const DriveSettings& settings, double time) {
    // check validitiy
    if (!areKinematicSettingsValid(settings) || !areVoltageSettingsValid(settings)) {
        return std::nullopt;
    }
    
    // find position, speed, and acceleration at given time
    const auto parameterState = plan.timeLaw.evaluate(time);

    if (!parameterState) {
        return std::nullopt;
    }

    const int maxOrder = requiredWheelDerivativeOrder(plan.headingSettings);
    const EvaluatedSpline sample = evaluateSpline(plan.spline, static_cast<float>(parameterState->u), maxOrder);

    // calculate wheel motion at specific u value
    const WheelPathCoefficients coefficients = calculateWheelPathCoefficients(settings, sample, plan.headingSettings);

    // convert planned parameter motion into eight voltages
    return calculateVoltages(settings, coefficients, *parameterState);
}
