#include "discretization.h"
#include <unsupported/Eigen/MatrixFunctions>

// calculates matrix to predict error at the next timestamp
DiscreteLinearModel discretizeRobotModel(const ContinuousLinearModel& continuous, double intervalSeconds) {
    // creates temporary table that combiens the robot state and the three acceleration inputs
    Eigen::Matrix<double, 9, 9> augmented = Eigen::Matrix<double, 9, 9>::Zero();

    // copies the state relationship and connects the three acceleration inputs
    augmented.topLeftCorner<6, 6>() = continuous.A;
    augmented.block<3, 3>(3, 6).setIdentity();

    // account for elapsed time 
    const Eigen::Matrix<double, 9, 9> transition = (augmented * intervalSeconds).exp();

    DiscreteLinearModel result;

    // extracts the relationship between the current and next state error
    result.A = transition.topLeftCorner<6, 6>();
    result.B = transition.topRightCorner<6, 3>() * continuous.B.bottomRows<3>();

    return result;
}
