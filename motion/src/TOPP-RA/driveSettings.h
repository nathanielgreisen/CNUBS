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

DriveSettings makeDriveSettings();