#include "robotModel.h"
#include <cmath>
#include <Eigen/QR>

// finds the relationship between all eight motor voltages and the robot's forward, sideways, and turning accelerations
std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    PreparedDriveDynamics result;

    // finds acceleration from voltage for each motor
    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelSettings& wheel = driveSettings.wheels[i];
        const WheelKinematics& coefficients = kinematics[i];
        const double forceScalePerVolt = modelSettings.motorForcePerVolt[i] * wheel.radius;

        result.accelerationFromVoltage(0, i) = forceScalePerVolt * coefficients.forwardCoefficient / modelSettings.massKg;
        result.accelerationFromVoltage(1, i) = forceScalePerVolt * coefficients.leftCoefficient / modelSettings.massKg;
        result.accelerationFromVoltage(2, i) = forceScalePerVolt * coefficients.rotationCoefficient / modelSettings.rotationalInertiaKgMm2;
    }

    // uses Eigen to solve the matrix math backwards
    const auto decomposition = result.accelerationFromVoltage.completeOrthogonalDecomposition();

    // check validity
    if (decomposition.rank() != 3) {
        return std::nullopt;
    }  

    // calculates the reverse relationship 
    result.voltageFromAcceleration = decomposition.solve(Eigen::Matrix3d::Identity());

    // check validity
    if (!result.voltageFromAcceleration.allFinite()) {
        return std::nullopt;
    }

    return result;
}

// finds voltage coefficients describing how much voltage each motor needs to reach the planned acceleration at a specific point
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path) {
    const double cosHeading = std::cos(path.heading);
    const double sinHeading = std::sin(path.heading);

    // calcuate the path derivatives
    const Eigen::Vector3d first {
        cosHeading * path.firstDerivative.x + sinHeading * path.firstDerivative.y,
        -sinHeading * path.firstDerivative.x + cosHeading * path.firstDerivative.y,
        path.headingDerivatives.first 
    };
    const Eigen::Vector3d second{
        cosHeading * path.secondDerivative.x + sinHeading * path.secondDerivative.y,
        -sinHeading * path.secondDerivative.x + cosHeading * path.secondDerivative.y,
        path.headingDerivatives.second
    };

    // find voltages based on what??? what is this used for?
    const Eigen::Matrix<double, 8, 1> accelerationVoltages = dynamics.voltageFromAcceleration * first;
    const Eigen::Matrix<double, 8, 1> squaredSpeedVoltages = dynamics.voltageFromAcceleration * second;

    DrivePathVoltageCoefficients result;

    // copies calcuated coefficients into DrivePathVoltageCoefficients struct
    for (std::size_t i = 0; i < result.accelerationCoefficient.size(); i++) {
        result.accelerationCoefficient[i] = accelerationVoltages[i];
        result.squaredSpeedCoefficient[i] = squaredSpeedVoltages[i];
    }

    // returns DrivePathVoltageCoefficients struct with calcuated coefficients 
    return result;
}

// predicts drivetrain acceleration from state and motor voltages (determines how voltage change effect the robot's physical movement)
RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, 
    const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    // translates robot state into robot centric perspective 
    const double cosHeading = std::cos(state[2]);
    const double sinHeading = std::sin(state[2]);
    const double forwardVelocity = cosHeading * state[3] + sinHeading * state[4];
    const double leftVelocity = -sinHeading * state[3] + cosHeading * state[4];
    const double angularVelocity = state[5];

    // physical robot forces
    double forwardForce = 0.0;
    double leftForce = 0.0;
    double turningTorque = 0.0;

    // iterates through all eight motors and sums up each of their forces
    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelSettings& wheel = driveSettings.wheels[i];
        const WheelKinematics& coefficients = kinematics[i];
        const double wheelSpeed = coefficients.forwardCoefficient * forwardVelocity + coefficients.leftCoefficient * leftVelocity + coefficients.rotationCoefficient * angularVelocity;
        double direction = 0.0;

        // checks wheel direction
        if (wheelSpeed > 0.0) {
            direction = 1.0;
        } else if (wheelSpeed < 0.0) {
            direction = -1.0;
        }

        // estimates voltage changes and pushing force 
        const double availableVoltage = motorVoltages[i] - wheel.kV * wheelSpeed - wheel.kS * direction;
        const double motorForce = modelSettings.motorForcePerVolt[i] * availableVoltage;
        const double forceScale = motorForce * wheel.radius;

        // sums each individual force
        forwardForce += forceScale * coefficients.forwardCoefficient;
        leftForce += forceScale * coefficients.leftCoefficient;
        turningTorque += forceScale * coefficients.rotationCoefficient;
    }

    // translates combined forces into predicted acceleration
    const double forwardAcceleration = forwardForce / modelSettings.massKg;
    const double leftAcceleration = leftForce / modelSettings.massKg;
    const double angularAcceleration = turningTorque / modelSettings.rotationalInertiaKgMm2;

    // returns predicted acceleration that the motor voltages will produce from TOPP-RA
    return {
        cosHeading * forwardAcceleration - sinHeading * leftAcceleration,
        sinHeading * forwardAcceleration + cosHeading * leftAcceleration,
        angularAcceleration
    };
}
