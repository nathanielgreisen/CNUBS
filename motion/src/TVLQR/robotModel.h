#pragma once
#include "TOPP-RA/driveSettings.h"
#include <array>
#include <Eigen/Core>
#include <optional>

// kilograms, millimeters, seconds
struct RobotAcceleration {
    double x;
    double y;
    double angular;
};

struct RobotModelSettings {
    double massKg = 8.437; // kilograms (approx 18.6 lb)
    double yawInertiaKgM2 = 0.181; // kg·m²

    // TODO: untuned values. 
    // Force per volt, in kg·mm/(s²·V), for each motor.
    std::array<double, 8> motorForcePerVolt{
        1000.0, 1000.0,
        1000.0, 1000.0,
        1000.0, 1000.0,
        1000.0, 1000.0
    };
};

struct PreparedDriveDynamics {
    // rows: forward, left, angular acceleration
    // columns: eight motor voltages
    Eigen::Matrix<double, 3, 8> accelerationFromVoltage;

    // rows: eight motor voltages
    // columns: forward, left, angular acceleration
    Eigen::Matrix<double, 8, 3> voltageFromAcceleration;

    // rows: voltage correction per motor
    // columns: forward, left, and angular componets of the accleration correction 
    Eigen::Matrix<double, 8, 3> voltageFromFrameRotation;
};

struct DrivePathVoltageCoefficients {
    std::array<double, 8> accelerationCoefficient;
    std::array<double, 8> squaredSpeedCoefficient;
};

std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path);
RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
