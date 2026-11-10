#pragma once
#include "driveSettings.h"
#include <array>

struct WheelPathCoefficients {
    // wheel anglular speed coefficient 
    std::array<float, 8> speedCoefficient;
    // wheel angular acceleration coefficient (derivative of speed coefficient)
    std::array<float, 8> speedCoefficientDerivative;
};

std::array<float, 8> calculateWheelSpeeds(const DriveSettings& settings, float forwardVelocity, 
    float leftVelocity, float angularVelocity);
 WheelPathCoefficients calculateWheelPathCoefficients(const DriveSettings& driveSettings, const std::vector<Point>& controlPoints,
    const std::vector<float>& knots, const HeadingSettings& headingSettings, float u);

