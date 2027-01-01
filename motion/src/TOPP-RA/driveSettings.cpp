#include "driveSettings.h"
#include <cmath>
#include <Eigen/Cholesky>
#include <Eigen/QR>

// calculates the effect of wheel friction for one wheel 
WheelFrictionResponse evaluateWheelFriction(const WheelSettings& wheel, double wheelSpeed) {
    const double transitionSpeed = wheel.frictionTransitionSpeed;
    const double blend = std::tanh(wheelSpeed / transitionSpeed);

    return {
        wheel.kS * blend,                                    // how much voltage to compensate for
        (wheel.kS / transitionSpeed) * (1.0 - blend * blend) // how quickly the voltage compensation changes as wheel speed changes
    };
}

// checks validity of drive constraints
bool areKinematicSettingsValid(const DriveSettings& settings) {
    for (const WheelSettings& wheel : settings.wheels) {
        // check nonfinite values
        if (!std::isfinite(wheel.position.x) || !std::isfinite(wheel.position.y) || !std::isfinite(wheel.rollingAngle) || !std::isfinite(wheel.radius) ||
            !std::isfinite(wheel.maxSpeed) || !std::isfinite(wheel.maxAcceleration) || !std::isfinite(wheel.minAcceleration)) {
            return false;
        }

        // check permitted ranges
        if (wheel.radius <= 0.0f || wheel.maxSpeed < 0.0f || wheel.maxAcceleration < 0.0f || wheel.minAcceleration > 0.0f) {
            return false;
        }
    }

    return true;
}

// checks validity of voltage settings
bool areVoltageSettingsValid(const DriveSettings& settings) {
    // checks settings are finite and have valid signs
    const auto positive = [](double value) {
        return std::isfinite(value) && value > 0.0;
    };
    const auto nonnegative = [](double value) {
        return std::isfinite(value) && value >= 0.0;
    };
    
    // checks battery settings
    if (!positive(settings.maximumVoltage) || !positive(settings.batteryVoltage) || !positive(settings.maximumBatteryCurrent) || !positive(settings.motorDriverEfficiency) ||
        settings.motorDriverEfficiency > 1.0 || !nonnegative(settings.auxiliaryCurrent) || settings.auxiliaryCurrent >= settings.maximumBatteryCurrent) {
        return false;
    }

    // checks feedforward values
    for (const WheelSettings& wheel : settings.wheels) {
        if (!nonnegative(wheel.kS) || !positive(wheel.kV) || !positive(wheel.backEmf) || wheel.kV < wheel.backEmf || !positive(wheel.resistance) || !positive(wheel.torqueConstant) ||
            !nonnegative(wheel.reflectedInertia) || !positive(wheel.maximumCurrent) || !positive(wheel.frictionTransitionSpeed)) {
            return false;
        }
    }

    return true;
}

// stores drive settings as coefficients for reusability across path samples 
std::array<WheelKinematics, 8> prepareDriveKinematics(const DriveSettings& settings) {
    std::array<WheelKinematics, 8> result{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const float inverseRadius = 1.0f / wheel.radius;
        const float forward = std::cos(wheel.rollingAngle) * inverseRadius;
        const float left = -std::sin(wheel.rollingAngle) * inverseRadius;

        result[i] = WheelKinematics{forward, left, wheel.position.y * forward + wheel.position.x * left};
    }

    return result; 
}

// converts robot motion into wheel speeds
static std::array<float, 8> calculateWheelSpeeds(const std::array<WheelKinematics, 8>& kinematics, float forwardVelocity, float leftVelocity, float angularVelocity) {
    std::array<float, 8> speeds{};

    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelKinematics& wheel = kinematics[i];
        
        // calculates wheel's angular speed from drive coefficients
        speeds[i] = wheel.forwardCoefficient * forwardVelocity + wheel.leftCoefficient * leftVelocity + wheel.rotationCoefficient * angularVelocity;
    }

    return speeds;
}

// calculates how wheel motion depends on progress through the spline 
WheelPathCoefficients calculateWheelPathCoefficients(const std::array<WheelKinematics, 8>& kinematics, const EvaluatedPathing& sample) {
    // position derivatives
    const Point& first = sample.firstDerivative;
    const Point& second = sample.secondDerivative;
    
    // heading
    const float heading = sample.heading;
    const float cosHeading = std::cos(heading);
    const float sinHeading = std::sin(heading);

    // makes position derivative robot-centric (derivatives are with respect to u, not time)
    const float forward = cosHeading * first.x + sinHeading * first.y;
    const float left = -sinHeading * first.x + cosHeading * first.y;

    // differentiate the rotated derivative with respect to u
    const float forwardDerivative = cosHeading * second.x + sinHeading * second.y + sample.headingFirstDerivative * left;
    const float leftDerivative = -sinHeading * second.x + cosHeading * second.y - sample.headingFirstDerivative * forward;

    // calculate wheel path coefficients
    WheelPathCoefficients result{};

    result.speedCoefficient = calculateWheelSpeeds(kinematics, forward, left, sample.headingFirstDerivative);
    result.speedCoefficientDerivative = calculateWheelSpeeds(kinematics, forwardDerivative, leftDerivative, sample.headingSecondDerivative);

    return result;      
}

// finds the relationship between all eight motor voltages and the robot's forward, sideways, and turning accelerations
std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings) {
    PreparedDriveDynamics result;

    // check voltage validity
    if (!areVoltageSettingsValid(driveSettings) || !std::isfinite(modelSettings.massKg) || modelSettings.massKg <= 0.0 || !std::isfinite(modelSettings.yawInertiaKgM2) || modelSettings.yawInertiaKgM2 <= 0.0) {
        return std::nullopt;
    }

    // creates matrices for inertia calculations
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

    // calculates how each motor shares the work to produce the desired force and torque
    const auto torqueAllocation = wheelMap.transpose().completeOrthogonalDecomposition();

    // check validity
    if (torqueAllocation.rank() != 3) {
        return std::nullopt;
    }  

    // calculates which motors must accelerate and what the corresponding voltage is
    const Eigen::Matrix3d bodyInertia = Eigen::Vector3d(modelSettings.massKg, modelSettings.massKg, modelSettings.yawInertiaKgM2).asDiagonal();
    const Eigen::Matrix<double, 8, 3> wheelInertia = inertia.matrix().asDiagonal() * wheelMap;
    const Eigen::Matrix3d effectiveInertia = bodyInertia + wheelMap.transpose() * wheelInertia;
    const Eigen::DiagonalMatrix<double, 3> toSI(0.001, 0.001, 1.0);
    const Eigen::DiagonalMatrix<double, 3> fromSi(1000.0, 1000.0, 1.0);
    const auto voltsPerTorque = torquePerVolt.inverse().matrix().eval();

    // solves the matrices to fill out the maps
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
        path.headingFirstDerivative
    };
    const Eigen::Vector3d second{
        cosHeading * path.secondDerivative.x + sinHeading * path.secondDerivative.y,
        -sinHeading * path.secondDerivative.x + cosHeading * path.secondDerivative.y,
        path.headingSecondDerivative
    };

    // convert acceleration to voltage for each motor
    const Eigen::Matrix<double, 8, 1> accelerationVoltages = dynamics.voltageFromAcceleration * first;
    const Eigen::Vector3d frameRotation{first.z() * first.y(), -first.z() * first.x(), 0.0};
    const Eigen::Matrix<double, 8, 1> squaredSpeedVoltages = dynamics.voltageFromAcceleration * second + dynamics.voltageFromFrameRotation * frameRotation;

    DrivePathVoltageCoefficients result;

    // copies calculated coefficients into DrivePathVoltageCoefficients struct
    for (std::size_t i = 0; i < result.accelerationCoefficient.size(); i++) {
        result.accelerationCoefficient[i] = accelerationVoltages[i];
        result.squaredSpeedCoefficient[i] = squaredSpeedVoltages[i];
    }

    // returns DrivePathVoltageCoefficients struct with calculated coefficients 
    return result;
}

