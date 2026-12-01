#pragma once
#include "robotModel.h"
#include <Eigen/Core>

using StateMatrix = Eigen::Matrix<double, 6, 6>;
using InputMatrix = Eigen::Matrix<double, 6, 8>;

// combined model for a single point on the trajectory
struct ContinuousLinearModel {
    StateMatrix A = StateMatrix::Zero();
    InputMatrix B = InputMatrix::Zero();
};

struct PreparedLinearization {
    // Rows: forward, left, angular acceleration
    // Columns: forward, left, angular velocity
    Eigen::Matrix<double, 3, 3> bodyVelocityResponse = Eigen::Matrix<double, 3, 3>::Zero();
};

PreparedLinearization prepareLinearization(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics);
