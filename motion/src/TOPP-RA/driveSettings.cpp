#include "driveSettings.h"
#include <cmath>

DriveSettings makeDriveSettings() {
    DriveSettings settings{};

    // TODO: These are all placeholder values
    // universal constraints
    constexpr float diagonal = pi / 4.0f;
    constexpr float forwardDistance = 150.0f; // millimeters 
    constexpr float sideDistance = 150.0f; // millimeters 
    constexpr float radius = 50.0f; // millimeters 

    // Each row: position, rolling angle, radius, max speed, max acceleration, min acceleration.
    // all units in millimeters and radians
    // robot +X = forward, +Y = left
    settings.wheels = {{
        // front right top
        {{forwardDistance, -sideDistance}, diagonal, radius, 20.0f, 40.0f, -40.0f},

        // front right bottom
        {{forwardDistance, -sideDistance}, diagonal, radius, 18.0f, 35.0f, -38.0f},

        // front left top
        {{forwardDistance, sideDistance}, -diagonal, radius, 20.0f, 40.0f, -40.0f},

        // front left bottom
        {{forwardDistance, sideDistance}, -diagonal, radius, 20.0f, 40.0f, -40.0f},

        // back right top
        {{-forwardDistance, -sideDistance}, -diagonal, radius, 20.0f, 40.0f, -40.0f},

        // back right bottom
        {{-forwardDistance, -sideDistance}, -diagonal, radius, 20.0f, 40.0f, -40.0f},

        // back left top
        {{-forwardDistance, sideDistance}, diagonal, radius, 20.0f, 40.0f, -40.0f},

        // back left bottom
        {{-forwardDistance, sideDistance}, diagonal, radius, 20.0f, 40.0f, -40.0f}
    }};
    
    return settings;
}

// checks validitity of drive contraints
bool areKinematicSettingsValid(const DriveSettings& settings) {
    for (const WheelSettings& wheel : settings.wheels) {
        // check nonfinte values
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

// checks validitity of volocity results
bool areVoltageSettingsValid(const DriveSettings& settings) {
    // checks nonfinite voltage constraints
    if (!std::isfinite(settings.maximumVoltage) || settings.maximumVoltage <= 0.0) {
        return false;
    }

    // checks nonfinite feedforward voltage values
    for (const WheelSettings& wheel : settings.wheels) {
        if (!std::isfinite(wheel.kS) || wheel.kS < 0.0 || !std::isfinite(wheel.kV) || wheel.kV <= 0.0 || !std::isfinite(wheel.kA) || wheel.kA < 0.0) {
            return false;
        }
    }

    return true;
}
