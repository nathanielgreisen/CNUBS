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

// stores drive settings as coefficients for reusability across path samples 
std::array<WheelKinematics, 8> prepareDriveKinematics(const DriveSettings& settings) {
    std::array<WheelKinematics, 8> result{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const float inverseRadius = 1.0f / wheel.radius;
        const float forward = std::cos(wheel.rollingAngle) * inverseRadius;
        const float left = std::sin(wheel.rollingAngle) * inverseRadius;

        result[i] = WheelKinematics{forward, left, -wheel.position.y * forward + wheel.position.x * left};
    }

    return result; 
}

// converts robot motion into wheel speeds
static std::array<float, 8> calculateWheelSpeeds(const std::array<WheelKinematics, 8>& kinematics, float forwardVelocity, float leftVelocity, float angularVelocity) {
    std::array<float, 8> speeds{};

    for (std::size_t i = 0; i < kinematics.size(); i++) {
        const WheelKinematics& wheel = kinematics[i];
        
        // calcuates wheel's angular speed from drive coefficients 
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
    const HeadingDerivatives headingDerivatives = sample.headingDerivatives;
    const float cosHeading = std::cos(heading);
    const float sinHeading = std::sin(heading);

    // makes position derivative robot-centric (derivatives are with respect to u, not time)
    const float forward = cosHeading * first.x + sinHeading * first.y;
    const float left = -sinHeading * first.x + cosHeading * first.y;

    // differentiate the rotated derivative with respect to u
    const float forwardDerivative = cosHeading * second.x + sinHeading * second.y + headingDerivatives.first * left;
    const float leftDerivative = -sinHeading * second.x + cosHeading * second.y - headingDerivatives.first * forward;

    // calculate wheel path coefficients
    WheelPathCoefficients result{};

    result.speedCoefficient = calculateWheelSpeeds(kinematics, forward, left, headingDerivatives.first);
    result.speedCoefficientDerivative = calculateWheelSpeeds(kinematics, forwardDerivative, leftDerivative, headingDerivatives.second);

    return result;      
}
