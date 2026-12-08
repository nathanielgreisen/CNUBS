#pragma once
#include "CNUBS/CNUBS.h"
#include "CNUBS/pathing.h"
#include <array>

// TODO: determine which settings are needed
struct WheelSettings {
    Point position;         // millimeters from robot center: +X forward, +Y right
    float rollingAngle;     // radians from forward, positive toward robot right
    float radius;           // millimeters
    float maxSpeed;         // wheel radians per second
    float maxAcceleration;  // non-negative ramp-up limit, wheel rad/s²
    float minAcceleration;  // non-positive braking limit, wheel rad/s²

    // feedforward coefficients based on wheel angular motion
    double kS = 0.0;        // volts
    double kV = 0.0;        // volts per radian per second
    double backEmf = 0.0;   // volts per wheel rad/s
    double resistance = 0.0; // ohms per motor
    double torqueConstant = 0.0; // N m at the wheel per amp
    double reflectedInertia = 0.0; // kg m² at the wheel, per motor
    double maximumCurrent = 0.0; // winding amps
}; 

struct WheelFrictionResponse {
    double voltage;           // volts
    double voltageDerivative; // volts per wheel rad/s 
};

struct DriveSettings {
    // Order: frontRightTop, frontRightBottom, frontLeftTop, frontLeftBottom, backRightTop, backRightBottom, backLeftTop, backLeftBottom
    std::array<WheelSettings, 8> wheels;

    double maximumVoltage = 0.0;
    double batteryVoltage = 0.0; // loaded voltage used to estimate pack current
    double maximumBatteryCurrent = 0.0; // sustained design budget
    double motorDriverEfficiency = 0.0;
    double auxiliaryCurrent = 0.0;
};

struct WheelKinematics {
    float forwardCoefficient;
    float leftCoefficient;
    float rotationCoefficient;
};

struct WheelPathCoefficients {
    // wheel angular speed coefficient 
    std::array<float, 8> speedCoefficient;
    // wheel angular acceleration coefficient (derivative of speed coefficient)
    std::array<float, 8> speedCoefficientDerivative;
};

DriveSettings makeDriveSettings();
WheelFrictionResponse evaluateWheelFriction(const WheelSettings& wheel, double wheelSpeed);
bool areKinematicSettingsValid(const DriveSettings& settings);
bool areVoltageSettingsValid(const DriveSettings& settings);
std::array<WheelKinematics, 8> prepareDriveKinematics(const DriveSettings& settings);
WheelPathCoefficients calculateWheelPathCoefficients(const std::array<WheelKinematics, 8>& kinematics, const EvaluatedPathing& sample);
