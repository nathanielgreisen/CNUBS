#pragma once
#include "TOPP-RA/driveSettings.h"
#include <array>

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

RobotAcceleration calculateRobotAcceleration(const std::array<float, 6>& state, const std::array<float, 8>& motorVoltages, const DriveSettings& driveSettings, 
    const std::array<WheelKinematics, 8>& kinematics, const RobotModelSettings& modelSettings);
