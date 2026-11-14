#pragma once
#include "CNUBS/pathing.h"
#include "driveSettings.h"
#include <array>

struct WheelKinematics {
    float forwardCoefficient;
    float leftCoefficient;
    float rotationCoefficient;
};

struct PreparedDriveKinematics {
    std::array<WheelKinematics, 8> wheels;
};

struct WheelPathCoefficients {
    // wheel angular speed coefficient 
    std::array<float, 8> speedCoefficient;
    // wheel angular acceleration coefficient (derivative of speed coefficient)
    std::array<float, 8> speedCoefficientDerivative;
};

PreparedDriveKinematics prepareDriveKinematics(const DriveSettings& settings);
std::array<float, 8> calculateWheelSpeeds(const PreparedDriveKinematics& kinematics, float forwardVelocity, float leftVelocity, float angularVelocity);
WheelPathCoefficients calculateWheelPathCoefficients(const PreparedDriveKinematics& kinematics, const EvaluatedPathing& sample);
