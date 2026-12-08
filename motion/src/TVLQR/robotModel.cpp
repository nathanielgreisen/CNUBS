#include "robotModel.h"
#include <cmath>
#include <Eigen/QR>
#include <Eigen/Cholesky>

// finds the relationship between all eight motor voltages and the robot's forward, sideways, and turning accelerations
std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    PreparedDriveDynamics result;

    // check voltage validity
    if (!areVoltageSettingsValid(driveSettings) || !std::isfinite(modelSettings.massKg) || modelSettings.massKg <= 0.0 || !std::isfinite(modelSettings.yawInertiaKgM2) || modelSettings.yawInertiaKgM2 <= 0.0) {
        return std::nullopt;
    }

    // creates matrixes for inertia calculations
    Eigen::Matrix<double, 8, 3> wheelMap;
    Eigen::Array<double, 8, 1> inertia;       
    Eigen::Array<double, 8, 1> torquePerVolt;

    // finds acceleration from voltage for each motor
    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelSettings& wheel = driveSettings.wheels[i];
        const WheelKinematics& coefficients = kinematics[i];
        wheelMap.row(i) << 1000.0 * coefficients.forwardCoefficient, 1000.0 * coefficients.leftCoefficient, coefficients.rotationCoefficient;
        inertia[i] = wheel.reflectedInertia;
        torquePerVolt[i] = wheel.torqueConstant / wheel.resistance;
    }

    // check wheel map validity
    if (!wheelMap.allFinite()) {
        return std::nullopt;
    }

    // calculates how each motor share the work to produce the desired force and torque
    const auto torqueAllocation = wheelMap.transpose().completeOrthogonalDecomposition();

    // check validity
    if (torqueAllocation.rank() != 3) {
        return std::nullopt;
    }  

    // calculates which motors must acclerate and what the corresponding voltage is
    const Eigen::Matrix3d bodyInertia = Eigen::Vector3d(modelSettings.massKg, modelSettings.massKg, modelSettings.yawInertiaKgM2).asDiagonal();
    const Eigen::Matrix<double, 8, 3> wheelInertia = inertia.matrix().asDiagonal() * wheelMap;
    const Eigen::Matrix3d effectiveInertia = bodyInertia + wheelMap.transpose() * wheelInertia;
    const Eigen::DiagonalMatrix<double, 3> toSI(0.001, 0.001, 1.0);
    const Eigen::DiagonalMatrix<double, 3> fromSi(1000.0, 1000.0, 1.0);
    const auto voltsPerTorque = torquePerVolt.inverse().matrix().eval();

    // solves the matrixes to fill out the maps
    result.accelerationFromVoltage = fromSi * effectiveInertia.llt().solve(
        wheelMap.transpose() * torquePerVolt.matrix().asDiagonal());
    result.voltageFromAcceleration = voltsPerTorque.asDiagonal() * (torqueAllocation.solve(bodyInertia) + wheelInertia) * toSI;
    result.voltageFromFrameRotation = voltsPerTorque.asDiagonal() * wheelInertia * toSI;

    // check validity
    if (!result.accelerationFromVoltage.allFinite() || !result.voltageFromAcceleration.allFinite() || !result.voltageFromFrameRotation.allFinite()) {
        return std::nullopt;
    }

    return result;
}

// finds voltage coefficients describing how much voltage each motor needs to reach the planned acceleration at a specific point
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path) {
    const double cosHeading = std::cos(path.heading);
    const double sinHeading = std::sin(path.heading);

    // calculate the path derivatives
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

    // convert acceleration to voltage for each motor
    const Eigen::Matrix<double, 8, 1> accelerationVoltages = dynamics.voltageFromAcceleration * first;
    const Eigen::Matrix<double, 8, 1> squaredSpeedVoltages = dynamics.voltageFromAcceleration * second;

    DrivePathVoltageCoefficients result;

    // copies calculated coefficients into DrivePathVoltageCoefficients struct
    for (std::size_t i = 0; i < result.accelerationCoefficient.size(); i++) {
        result.accelerationCoefficient[i] = accelerationVoltages[i];
        result.squaredSpeedCoefficient[i] = squaredSpeedVoltages[i];
    }

    // returns DrivePathVoltageCoefficients struct with calculated coefficients 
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

        // estimates voltage changes and pushing force 
        const double frictionCompensation = evaluateWheelFriction(wheel, wheelSpeed).voltage;
        const double availableVoltage = motorVoltages[i] - wheel.kV * wheelSpeed - frictionCompensation;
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
    const double yawInertiaKgMm2 = modelSettings.yawInertiaKgM2 * 1'000'000.0;
    const double angularAcceleration = turningTorque / yawInertiaKgMm2;

    // returns predicted acceleration that the motor voltages will produce from TOPP-RA
    return {
        cosHeading * forwardAcceleration - sinHeading * leftAcceleration,
        sinHeading * forwardAcceleration + cosHeading * leftAcceleration,
        angularAcceleration
    };
}
