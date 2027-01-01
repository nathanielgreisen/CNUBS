#pragma once
#include "TOPP-RA/driveSettings.h"

// Continuous model (how quickly the error changes)

using StateMatrix = Eigen::Matrix<double, 6, 6>;
using InputMatrix = Eigen::Matrix<double, 6, 8>;

// combined model for a single point on the trajectory
struct ContinuousLinearModel {
    StateMatrix A = StateMatrix::Zero(); // robot state changes
    InputMatrix B = InputMatrix::Zero(); // motor voltage changes 
};

struct PreparedLinearization {
    // Rows: forward, left, angular acceleration
    // Columns: forward, left, angular velocity
    Eigen::Matrix<double, 3, 3> bodyVelocityResponse = Eigen::Matrix<double, 3, 3>::Zero();
};

PreparedLinearization prepareLinearization(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics);
ContinuousLinearModel linearizeRobotModel(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, 
    const PreparedDriveDynamics& dynamics, const PreparedLinearization& prepared);
