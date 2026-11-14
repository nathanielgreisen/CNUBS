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

    // feedforward coefficients based on wheel angular motion
    double kS = 0.0;        // volts
    double kV = 0.0;        // volts per radian per second
    double kA = 0.0;        // volts per radian per second²
}; 

struct DriveSettings {
    // Order: frontRightTop, frontRightBottom, frontLeftTop, frontLeftBottom, backRightTop, backRightBottom, backLeftTop, backLeftBottom
    std::array<WheelSettings, 8> wheels;

    double maximumVoltage = 0.0;
};

DriveSettings makeDriveSettings();
bool areKinematicSettingsValid(const DriveSettings& settings);
bool areVoltageSettingsValid(const DriveSettings& settings);
