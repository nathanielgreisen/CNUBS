#include "driveSettings.h"
#include <algorithm>
#include <cmath>

DriveSettings makeDriveSettings() {
    DriveSettings settings{};
    // TODO: Tune performance limits and feedforward
    // universal drive constraints
    settings.maximumVoltage = 11.0; // volts
    constexpr float maxWheelSpeed = 600.0f * 2.0f * pi / 60.0f; // blue vex motors 

    // Measured wheel geometry in millimeters; +X = forward, +Y = right.
    constexpr Point frontRight{143.825f, 136.525f};
    constexpr Point frontLeft{143.8275f, -136.525f};
    constexpr Point backRight{-141.7955f, 145.669f};
    constexpr Point backLeft{-141.7955f, -145.669f};
    constexpr float radius = 69.85f / 2.0f;
    constexpr float diagonal = pi / 4.0f;

    // Each row: position, rolling angle, radius, max speed, max wheel angular acceleration, min wheel angular acceleration
    // all units in millimeters and radians
    // robot +X = forward, +Y = right
    settings.wheels = {{
        // front right top
        {frontRight, -diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // front right bottom
        {frontRight, -diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // front left top
        {frontLeft, diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // front left bottom
        {frontLeft, diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // back right top
        {backRight, diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // back right bottom
        {backRight, diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // back left top
        {backLeft, -diagonal, radius, maxWheelSpeed, 60.0f, -90.0f},

        // back left bottom
        {backLeft, -diagonal, radius, maxWheelSpeed, 60.0f, -90.0f}
    }};

    // calculate wheel feedforward values
    for (WheelSettings& wheel : settings.wheels) {
        wheel.kS = 2.42; // TODO: voltage needed to overcome wheel friction (check that implimentation also works for this)
        // wheel.kV = 0.171; //volts per wheel rad/s, between clean fits (~0.12) and (12 - kS) / free speed (~0.145) 
        wheel.kV = settings.maximumVoltage / maxWheelSpeed;
        wheel.kA = 0.059; // TODO: This is theroetical and needs to be physically measured
    }

    // Smoothing window and jerk limit from the robot's wobble frequency (ct_analyze.py prints it
    // as WOBBLE from the field test suite). A moving average one wobble period long cancels that
    // wobble, and the jerk limit is the largest acceleration change spread over the window.
    // 4.0 Hz reproduces the previous hand-picked 250 ms / 600 rad/s^3 until it is measured.
    constexpr double wobbleHz = 4.0; // TODO: measure per robot configuration (lift down / lift up)
    constexpr double minimumWindowMs = 150.0; // keep the average spanning several planner nodes
    settings.smoothingWindowMs = std::max(minimumWindowMs, 1000.0 / wobbleHz);
    for (WheelSettings& wheel : settings.wheels) {
        wheel.maxJerk = (wheel.maxAcceleration - wheel.minAcceleration) / (settings.smoothingWindowMs / 1000.0);
    }

    return settings;
}

// checks validity of drive constraints
bool areKinematicSettingsValid(const DriveSettings& settings) {
    if (!std::isfinite(settings.smoothingWindowMs) || settings.smoothingWindowMs <= 0) return false;
    for (const WheelSettings& wheel : settings.wheels) {
        if (!std::isfinite(wheel.maxJerk) || wheel.maxJerk <= 0) return false;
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
    const Point& third = sample.thirdDerivative;
    const float rotatedSecondForward = cosHeading*second.x + sinHeading*second.y;
    const float rotatedSecondLeft = -sinHeading*second.x + cosHeading*second.y;
    const float headingSpeed = headingDerivatives.first;
    const float forwardSecond = cosHeading*third.x + sinHeading*third.y
        + 2*headingSpeed*rotatedSecondLeft + headingDerivatives.second*left - headingSpeed*headingSpeed*forward;
    const float leftSecond = -sinHeading*third.x + cosHeading*third.y
        - 2*headingSpeed*rotatedSecondForward - headingDerivatives.second*forward - headingSpeed*headingSpeed*left;
    result.speedCoefficientSecondDerivative = calculateWheelSpeeds(kinematics, forwardSecond, leftSecond, headingDerivatives.third);

    return result;      
}
