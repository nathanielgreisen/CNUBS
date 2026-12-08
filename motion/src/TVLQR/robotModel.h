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
    double massKg = 9.0718474; // approximately 20 lb
    double yawInertiaKgM2 = 0.22; // initial 15-inch cube estimate
};

struct PreparedDriveDynamics {
    // rows: forward, left, angular acceleration
    // columns: eight motor voltages
    Eigen::Matrix<double, 3, 8> accelerationFromVoltage;

    // rows: eight motor voltages
    // columns: forward, left, angular acceleration
    Eigen::Matrix<double, 8, 3> voltageFromAcceleration;
    Eigen::Matrix<double, 8, 3> voltageFromFrameRotation;
};

// Extra term when differentiating body-frame velocity.
inline Eigen::Vector3d bodyFrameRotation(const Eigen::Vector3d& velocity) {
    return {velocity.z() * velocity.y(), -velocity.z() * velocity.x(), 0.0};
}

struct DrivePathVoltageCoefficients {
    std::array<double, 8> accelerationCoefficient;
    std::array<double, 8> squaredSpeedCoefficient;
};

std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path);
RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
