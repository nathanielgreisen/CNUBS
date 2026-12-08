#include "robotModel.h"
#include <cmath>
#include <limits>
#include <Eigen/Cholesky>
#include <Eigen/QR>

std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings,
    const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    if (!areVoltageSettingsValid(driveSettings) || !std::isfinite(modelSettings.massKg) ||
        modelSettings.massKg <= 0.0 || !std::isfinite(modelSettings.yawInertiaKgM2) ||
        modelSettings.yawInertiaKgM2 <= 0.0) {
        return std::nullopt;
    }

    Eigen::Matrix<double, 8, 3> wheelMap;
    Eigen::Array<double, 8, 1> inertia, torquePerVolt;
    for (std::size_t i = 0; i < kinematics.size(); ++i) {
        const auto& k = kinematics[i];
        const auto& wheel = driveSettings.wheels[i];
        // Convert translation to metres for the torque and inertia calculations.
        wheelMap.row(i) << 1000.0 * k.forwardCoefficient, 1000.0 * k.leftCoefficient, k.rotationCoefficient;
        inertia[i] = wheel.reflectedInertia;
        torquePerVolt[i] = wheel.torqueConstant / wheel.resistance;
    }
    if (!wheelMap.allFinite()) {
        return std::nullopt;
    }
    const auto torqueAllocation = wheelMap.transpose().completeOrthogonalDecomposition();
    if (torqueAllocation.rank() != 3) {
        return std::nullopt;
    }

    const Eigen::Matrix3d bodyInertia =
        Eigen::Vector3d(modelSettings.massKg, modelSettings.massKg, modelSettings.yawInertiaKgM2).asDiagonal();
    const Eigen::Matrix<double, 8, 3> wheelInertia = inertia.matrix().asDiagonal() * wheelMap;
    const Eigen::Matrix3d effectiveInertia = bodyInertia + wheelMap.transpose() * wheelInertia;
    const Eigen::DiagonalMatrix<double, 3> toSI(0.001, 0.001, 1.0);
    const Eigen::DiagonalMatrix<double, 3> fromSI(1000.0, 1000.0, 1.0);
    const auto voltsPerTorque = torquePerVolt.inverse().matrix().eval();

    PreparedDriveDynamics result;
    result.accelerationFromVoltage = fromSI * effectiveInertia.llt().solve(
        wheelMap.transpose() * torquePerVolt.matrix().asDiagonal());
    result.voltageFromAcceleration = voltsPerTorque.asDiagonal() *
        (torqueAllocation.solve(bodyInertia) + wheelInertia) * toSI;
    result.voltageFromFrameRotation = voltsPerTorque.asDiagonal() * wheelInertia * toSI;
    if (!result.accelerationFromVoltage.allFinite() || !result.voltageFromAcceleration.allFinite() ||
        !result.voltageFromFrameRotation.allFinite()) {
        return std::nullopt;
    }
    return result;
}

DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics,
    const EvaluatedPathing& path) {
    const double cs = std::cos(path.heading);
    const double sn = std::sin(path.heading);
    const Eigen::Vector3d first{
        cs * path.firstDerivative.x + sn * path.firstDerivative.y,
        -sn * path.firstDerivative.x + cs * path.firstDerivative.y,
        path.headingDerivatives.first
    };
    // Rotate the actual field acceleration. Only the wheel inertia uses the derivative in the rotating frame.
    const Eigen::Vector3d second{
        cs * path.secondDerivative.x + sn * path.secondDerivative.y,
        -sn * path.secondDerivative.x + cs * path.secondDerivative.y,
        path.headingDerivatives.second
    };
    const Eigen::Matrix<double, 8, 1> acceleration = dynamics.voltageFromAcceleration * first;
    const Eigen::Matrix<double, 8, 1> squaredSpeed = dynamics.voltageFromAcceleration * second +
        dynamics.voltageFromFrameRotation * bodyFrameRotation(first);
    DrivePathVoltageCoefficients result;
    for (std::size_t i = 0; i < result.accelerationCoefficient.size(); ++i) {
        result.accelerationCoefficient[i] = acceleration[i];
        result.squaredSpeedCoefficient[i] = squaredSpeed[i];
    }
    return result;
}

RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state,
    const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings,
    const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    const auto dynamics = prepareDriveDynamics(driveSettings, kinematics, modelSettings);
    if (!dynamics) {
        const double invalid = std::numeric_limits<double>::quiet_NaN();
        return {invalid, invalid, invalid};
    }
    const double heading = state[2];
    const double cs = std::cos(heading);
    const double sn = std::sin(heading);
    const Eigen::Vector3d velocity{cs * state[3] + sn * state[4], -sn * state[3] + cs * state[4], state[5]};
    Eigen::Matrix<double, 8, 1> effectiveVoltage;
    for (std::size_t i = 0; i < kinematics.size(); ++i) {
        const auto& k = kinematics[i];
        const double speed = Eigen::Vector3d(k.forwardCoefficient, k.leftCoefficient, k.rotationCoefficient).dot(velocity);
        const auto& wheel = driveSettings.wheels[i];
        effectiveVoltage[i] = motorVoltages[i] - wheel.kV * speed - evaluateWheelFriction(wheel, speed).voltage;
    }
    const Eigen::Vector3d acceleration = dynamics->accelerationFromVoltage *
        (effectiveVoltage - dynamics->voltageFromFrameRotation * bodyFrameRotation(velocity));
    return {cs * acceleration.x() - sn * acceleration.y(), sn * acceleration.x() + cs * acceleration.y(), acceleration.z()};
}
