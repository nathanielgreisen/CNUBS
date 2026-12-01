#pragma once
#include "TOPP-RA/driveSettings.h"
#include <array>
#include <Eigen/Core>
#include <optional>

// all units are in kilograms, millimeters, and seconds 

struct RobotAcceleration {
    double x;       // field X acceleration, mm/s²
    double y;       // field Y acceleration, mm/s²
    double angular; // angular acceleration, rad/s²
};

// TODO: the robot measurements are not tuned
struct RobotModelSettings {
    double massKg = 10.0; // robot mass in kilograms
    double rotationalInertiaKgMm2 = 100000.0; // rotational inertia in kg·mm²

    // force contribution from each motor (force along the wheel's rolling direction)
    std::array<double, 8> motorForcePerVolt{ // force per volt, in kg·mm/(s²·V)
        1000.0, 1000.0,
        1000.0, 1000.0,
        1000.0, 1000.0,
        1000.0, 1000.0
    };
};

// this stores the relationship between the motors voltages and the driving accelerations
struct PreparedDriveDynamics {
    // Rows: forward, left, angular acceleration
    // Columns: the eight individual motors
    Eigen::Matrix<double, 3, 8> accelerationFromVoltage;
    
    // Rows: the eight individual motors
    // Columns: forward, left, angular acceleration
    Eigen::Matrix<double, 8, 3> voltageFromAcceleration;
};

// holds the calculated coefficients for voltages for each motor 
struct DrivePathVoltageCoefficients {
    std::array<double, 8> accelerationCoefficient;
    std::array<double, 8> squaredSpeedCoefficient;
};

std::optional<PreparedDriveDynamics> prepareDriveDynamics(const DriveSettings& driveSettings, const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
DrivePathVoltageCoefficients calculateDrivePathVoltageCoefficients(const PreparedDriveDynamics& dynamics, const EvaluatedPathing& path);
RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, 
    const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
