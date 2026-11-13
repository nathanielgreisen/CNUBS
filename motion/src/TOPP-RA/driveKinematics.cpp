#include "driveKinematics.h"
#include <cmath>

// converts robot motion into wheel speeds
std::array<float, 8> calculateWheelSpeeds(const DriveSettings& settings, float forwardVelocity, float leftVelocity, float angularVelocity) {
    std::array<float, 8> speeds{};

    for (std::size_t i = 0; i <settings.wheels.size(); i++) {
        const WheelSettings& wheel = settings.wheels[i];

        // translation plus velocity caused by robot rotation
        const float velocityX = forwardVelocity - angularVelocity * wheel.position.y;
        const float velocityY = leftVelocity + angularVelocity * wheel.position.x;

        // compute wheel's position rolling direction 
        const float rollingVelocity = std::cos(wheel.rollingAngle) * velocityX + std::sin(wheel.rollingAngle) * velocityY;

        speeds[i] = rollingVelocity / wheel.radius;
    }

    return speeds;
}

// helper for deciding what derivative order to use
int requiredWheelDerivativeOrder(const HeadingSettings& headingSettings) {
    return std::holds_alternative<TangentHeadingSetting>(headingSettings) ? 3 : 2;
}

// calculates how wheel motion depends on progress through the spline 
WheelPathCoefficients calculateWheelPathCoefficients(const DriveSettings& driveSettings, const EvaluatedSpline& sample, const HeadingSettings& headingSettings) {
    // position derivatives
    const Point& first = sample.values[1];
    const Point& second = sample.values[2];
    
    // heading
    const float heading = calculateHeading(sample, headingSettings);
    const HeadingDerivatives headingDerivatives = evaluateHeadingDerivatives(sample, headingSettings);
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

    result.speedCoefficient = calculateWheelSpeeds(driveSettings, forward, left, headingDerivatives.first);
    result.speedCoefficientDerivative = calculateWheelSpeeds(driveSettings, forwardDerivative, leftDerivative, headingDerivatives.second);

    return result;      
}
