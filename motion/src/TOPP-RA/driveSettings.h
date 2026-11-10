#pragma once
#include "CNUBS/CNUBS.h"
#include "CNUBS/heading.h"
#include <array>

// TODO: determine which settings are needed
struct WheelSettings {
    Point position;         // millimeters from robot center
    float rollingAngle;     // radians, measured from robot +X
    float radius;           // millimeters
    float maxSpeed;         // wheel radians per second
    float maxAcceleration;  // positive bound, wheel radians per second²
    float minAcceleration;  // negative bound, wheel radians per second²
}; 

struct DriveSettings {
    // Order: frontRightTop, frontRightBottom, frontLeftTop, frontLeftBottom, backRightTop, backRightBottom, backLeftTop, backLeftBottom
    std::array<WheelSettings, 8> wheels;
};

struct WheelPathCoefficients {
    // wheel anglular speed
    std::array<float, 8> speedCoefficient;
    // wheel angular accerleration 
    std::array<float, 8> speedCoefficientDerivative;
};

DriveSettings makeDriveSettings();
WheelPathCoefficients calculateWheelPathCoefficients(const DriveSettings& driveSettings, const std::vector<Point>& controlPoints,
    const std::vector<float>& knots, const HeadingSettings& headingSettings, float u);
