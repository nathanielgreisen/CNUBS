#include "driveSettings.h"
#include <cmath>

DriveSettings makeDriveSettings() {
    DriveSettings settings{};
    // Drive-only configuration for the eight-motor test robot.
    settings.maximumVoltage = 8.5; // usable voltage ceiling per motor TODO: we might want individual motors to hit 12 volts instead of blindly capping
    settings.batteryVoltage = 11.8;
    settings.maximumBatteryCurrent = 16.0;
    settings.motorDriverEfficiency = 0.59;
    settings.auxiliaryCurrent = 0.67;
    constexpr float maxWheelSpeed = 600.0f * 2.0f * pi / 60.0f; // blue vex motors

    // Measured wheel geometry in millimeters; +X = forward, +Y = right.
    constexpr Point frontRight{143.825f, 136.525f};
    constexpr Point frontLeft{143.8275f, -136.525f};
    constexpr Point backRight{-141.7955f, 145.669f};
    constexpr Point backLeft{-141.7955f, -145.669f};
    constexpr float radius = 32.5f;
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

    for (WheelSettings& wheel : settings.wheels) {
        wheel.kS = 1.559;
        wheel.kV = 0.1686; // back-EMF plus speed-dependent friction
        wheel.backEmf = 0.1503;
        wheel.resistance = 2.414;
        wheel.torqueConstant = 0.1258; // initial estimate at 1:1 gearing
        wheel.reflectedInertia = 0.0001;
        wheel.maximumCurrent = 1.8; // below the ~1.89 A low-speed trip seen in the logs
    }
    
    return settings;
}

// calculates the effect of wheel friction for one wheel 
WheelFrictionResponse evaluateWheelFriction(const WheelSettings& wheel, double wheelSpeed) {
    constexpr double transitionSpeed = 1.0; // wheel rad/s TODO: This is not tuned!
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
    // checks nonfinite voltage constraints
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto nonnegative = [](double value) { return std::isfinite(value) && value >= 0.0; };
    if (!positive(settings.maximumVoltage) || !positive(settings.batteryVoltage) ||
        !positive(settings.maximumBatteryCurrent) || !positive(settings.motorDriverEfficiency) ||
        settings.motorDriverEfficiency > 1.0 || !nonnegative(settings.auxiliaryCurrent) ||
        settings.auxiliaryCurrent >= settings.maximumBatteryCurrent) {
        return false;
    }

    // checks nonfinite feedforward voltage values
    for (const WheelSettings& wheel : settings.wheels) {
        if (!nonnegative(wheel.kS) || !positive(wheel.kV) || !positive(wheel.backEmf) ||
            wheel.kV < wheel.backEmf || !positive(wheel.resistance) || !positive(wheel.torqueConstant) ||
            !nonnegative(wheel.reflectedInertia) || !positive(wheel.maximumCurrent)) {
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

    return result;      
}
