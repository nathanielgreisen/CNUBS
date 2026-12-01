#pragma once
#include <Eigen/Core>

using StateMatrix = Eigen::Matrix<double, 6, 6>;
using InputMatrix = Eigen::Matrix<double, 6, 8>;

// combined model for a single point on the trajectory
struct ContinousLinearModel {
    StateMatrix A = StateMatrix::Zero();
    InputMatrix B = InputMatrix::Zero();
};

