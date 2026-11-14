#include "driveKinematics.h"
#include <cmath>

// stores drive settings as coefficients for reusability across path samples 
PreparedDriveKinematics prepareDriveKinematics(const DriveSettings& settings) {
    PreparedDriveKinematics result{};

    for (std::size_t i = 0; i < settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];
        const float inverseRadius = 1.0f / wheel.radius;
        const float forward = std::cos(wheel.rollingAngle) * inverseRadius;
        const float left = std::sin(wheel.rollingAngle) * inverseRadius;

        result.wheels[i] = WheelKinematics{forward, left, -wheel.position.y * forward + wheel.position.x * left};
    }

    return result; 
}

// converts robot motion into wheel speeds
std::array<float, 8> calculateWheelSpeeds(const PreparedDriveKinematics& kinematics, float forwardVelocity, float leftVelocity, float angularVelocity) {
    std::array<float, 8> speeds{};

    for (std::size_t i = 0; i < kinematics.wheels.size(); i++) {
        const WheelKinematics& wheel = kinematics.wheels[i];
        
        // calcuates wheel's angular speed from drive coefficients 
        speeds[i] = wheel.forwardCoefficient * forwardVelocity + wheel.leftCoefficient * leftVelocity + wheel.rotationCoefficient * angularVelocity;
    }

    return speeds;
}

// calculates how wheel motion depends on progress through the spline 
WheelPathCoefficients calculateWheelPathCoefficients(const PreparedDriveKinematics& kinematics, const EvaluatedPathing& sample) {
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
