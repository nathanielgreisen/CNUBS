#pragma once
#include "Robot/robotConfig.h"
#include "CNUBS/pathing.h"
#include <array>

struct WheelFrictionResponse {
    double voltage;           // volts
    double voltageDerivative; // volts per wheel rad/s 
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

WheelFrictionResponse evaluateWheelFriction(const WheelSettings& wheel, double wheelSpeed);
bool areKinematicSettingsValid(const DriveSettings& settings);
bool areVoltageSettingsValid(const DriveSettings& settings);
std::array<WheelKinematics, 8> prepareDriveKinematics(const DriveSettings& settings);
WheelPathCoefficients calculateWheelPathCoefficients(const std::array<WheelKinematics, 8>& kinematics, const EvaluatedPathing& sample);
