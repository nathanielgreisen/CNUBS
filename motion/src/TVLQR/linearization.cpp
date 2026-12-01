#include "linearization.h"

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

    // TODO: impliment to account for friction
    return result;
}