#pragma once
#include "driveSettings.h"
#include <array>

struct WheelPathCoefficients {
    // wheel angular speed coefficient 
    std::array<float, 8> speedCoefficient;
    // wheel angular acceleration coefficient (derivative of speed coefficient)
    std::array<float, 8> speedCoefficientDerivative;
};

std::array<float, 8> calculateWheelSpeeds(const DriveSettings& settings, float forwardVelocity, 
    float leftVelocity, float angularVelocity);
int requiredWheelDerivativeOrder(const HeadingSettings& headingSettings);
WheelPathCoefficients calculateWheelPathCoefficients(const DriveSettings& driveSettings, const EvaluatedSpline& sample, const HeadingSettings& headingSettings);

