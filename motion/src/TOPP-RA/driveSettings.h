#pragma once
#include "Robot/robotConfig.h"
#include "CNUBS/pathing.h"
#include <array>
#include <Eigen/Core>
#include <optional>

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

struct PreparedDriveDynamics {
    // rows: forward, left, angular acceleration
    // columns: eight motor voltages
    Eigen::Matrix<double, 3, 8> accelerationFromVoltage;

    // rows: eight motor voltages
    // columns: forward, left, angular acceleration
    Eigen::Matrix<double, 8, 3> voltageFromAcceleration;

    // rows: voltage correction per motor
    // columns: forward, left, and angular components of the acceleration correction 
    Eigen::Matrix<double, 8, 3> voltageFromFrameRotation;
};

struct DrivePathVoltageCoefficients {
    std::array<double, 8> accelerationCoefficient;
    std::array<double, 8> squaredSpeedCoefficient;
};

WheelFrictionResponse evaluateWheelFriction(const WheelSettings& wheel, double wheelSpeed);
bool areKinematicSettingsValid(const DriveSettings& settings);
bool areVoltageSettingsValid(const DriveSettings& settings);
std::array<WheelKinematics, 8> prepareDriveKinematics(const DriveSettings& settings);
WheelPathCoefficients calculateWheelPathCoefficients(const std::array<WheelKinematics, 8>& kinematics, const EvaluatedPathing& sample);
std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path);
