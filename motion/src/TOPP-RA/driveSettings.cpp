#include "driveSettings.h"

DriveSettings makeDriveSettings() {
    DriveSettings settings{};

    const constexpr float pi = 3.14159265358979323846f;

    // TODO: These are all placeholder values
    // univeral measurements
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
