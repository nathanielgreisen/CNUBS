#include "linearization.h"
#include <cmath>

// predicts how forward acceleration changes with change in forward velocity
PreparedLinearization prepareLinearization(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const PreparedDriveDynamics& dynamics) {
    PreparedLinearization result;

    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelKinematics& coefficients = kinematics[i];

        // places coefficients into matrix 
        const Eigen::RowVector3d wheelVelocityCoefficients{coefficients.forwardCoefficient, coefficients.leftCoefficient, coefficients.rotationCoefficient};

        // sums how velocity changes affect acceleration (while voltage stays constant)
        result.bodyVelocityResponse -= driveSettings.wheels[i].kV * dynamics.accelerationFromVoltage.col(i) * wheelVelocityCoefficients;
    }
    
    return result;
}

// TODO: implement to account for friction

// predicts how robot state and motor voltage varieties change the robot's planned motion
ContinuousLinearModel linearizeRobotModel(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const PreparedDriveDynamics& dynamics, const PreparedLinearization& prepared) {
    ContinuousLinearModel result;
    const double heading = state[2];
    const double cosHeading = std::cos(heading);
    const double sinHeading = std::sin(heading);

    // builds table that converts robot-centric values into field-centric values
    Eigen::Matrix3d bodyToField;
    bodyToField << 
        cosHeading, -sinHeading, 0.0,
        sinHeading, cosHeading, 0.0,
        0.0, 0.0, 1.0;

    // creates column of voltages 
    const Eigen::Vector3d fieldVelocity{state[3], state[4], state[5]};

    // translates field-centric velocities into robot-centric velocities 
    const Eigen::Vector3d bodyVelocity = bodyToField.transpose() * fieldVelocity;

    // the relationship between velocity and how quickly position changes is always 1:1
    result.A(0, 3) = 1.0;
    result.A(1, 4) = 1.0;
    result.A(2, 5) = 1.0;

    // describes how each motor's voltage affects field-centric acceleration
    result.B.block<3, 8>(3, 0) = bodyToField * dynamics.accelerationFromVoltage;

    // describes how velocity changes affect acceleration (while voltage stays constant)
    result.A.block<3, 3>(3, 3) = bodyToField * prepared.bodyVelocityResponse * bodyToField.transpose();

    // calculates the predicted acceleration in all three robot directions
    Eigen::Vector3d bodyAcceleration = prepared.bodyVelocityResponse * bodyVelocity;

    for (std::size_t i = 0; i < motorVoltages.size(); i++) {
        bodyAcceleration += dynamics.accelerationFromVoltage.col(i) * motorVoltages[i];
    }

    const Eigen::Vector3d velocityHeadingDerivative{
        bodyVelocity[1],  // change in forward velocity
        -bodyVelocity[0], // change in left velocity
        0.0};             // angular velocity does not change

    // calculates how acceleration changes based on heading change
    Eigen::Vector3d headingResponse = prepared.bodyVelocityResponse * velocityHeadingDerivative;

    headingResponse[0] -= bodyAcceleration[1];
    headingResponse[1] += bodyAcceleration[0];

    // stores the complete effect of heading changes 
    result.A.block<3, 1>(3, 2) = bodyToField * headingResponse;

    // returns both the completed matrices 
    return result;
}