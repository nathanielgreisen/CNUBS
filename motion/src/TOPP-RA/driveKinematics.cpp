#include "driveKinematics.h"
#include <cmath>

std::array<float, 8> calculateWheelSpeeds(const DriveSettings& settings, float forwardVelocity, float leftVelocity, float angularVelocity) {
    std::array<float, 8> speeds{};

    for (int i = 0; i <settings.wheels.size(); i++) {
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