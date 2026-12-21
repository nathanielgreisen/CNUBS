#pragma once
#include "CNUBS/CNUBS.h"
#include <array>

struct WheelSettings {
    Point position;                      // millimeters from robot center: +X forward, +Y right
    float rollingAngle;                  // radians from forward, positive toward robot right
    float radius;                        // millimeters
    float maxSpeed;                      // wheel radians per second
    float maxAcceleration;               // non-negative ramp-up limit, wheel rad/s²
    float minAcceleration;               // non-positive braking limit, wheel rad/s²

    // feedforward coefficients based on wheel angular motion
    double kS = 0.0;                      // volts
    double kV = 0.0;                      // volts per radian per second
    double backEmf = 0.0;                 // V per wheel rad/s
    double resistance = 0.0;              // ohms per motor
    double torqueConstant = 0.0;          // N·m per amp at the wheel
    double reflectedInertia = 0.0;        // kg·m² at the wheel, per motor
    double maximumCurrent = 0.0;          // winding amp
    double frictionTransitionSpeed = 0.0; // wheel rad/s
}; 

struct DriveSettings {
    // Order: frontRightTop, frontRightBottom, frontLeftTop, frontLeftBottom, backRightTop, backRightBottom, backLeftTop, backLeftBottom
    std::array<WheelSettings, 8> wheels;

    double maximumVoltage = 0.0;          // volts
    double batteryVoltage = 0.0;          // volts
    double maximumBatteryCurrent = 0.0;   // amps
    double motorDriverEfficiency = 0.0;   // percentage
    double auxiliaryCurrent = 0.0;        // amps
};

struct RobotModelSettings {
    double massKg = 0.0;                  // kilograms
    double yawInertiaKgM2 = 0.0;          // kg·m²
};

struct RobotConfig {
    DriveSettings drive;
    RobotModelSettings model;
};

RobotConfig makeSmallRobotConfig();
RobotConfig makeDefaultRobotConfig();
RobotConfig makeBigRobotConfig();
