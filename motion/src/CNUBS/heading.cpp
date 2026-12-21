#include "heading.h"
#include <cmath>
#include <stdexcept>

// All angles are computed and used in radians
float constantHeading(const ConstantHeadingSetting& settings) {
    return settings.angle;
}

float tangentHeading(const TangentHeadingSetting& settings, float dxdu, float dydu) {
    float angle = std::atan2(dydu, dxdu);

    if (std::hypot(dxdu, dydu) < 1e-6f) {
        throw std::domain_error("Tangent heading is undefined. The curve derivative is zero.");
    }

    return angle + settings.offset;
}

float linearHeading(const LinearHeadingSetting& settings, float u) {
    // Angle is purposefully unwrapped for TOPP-RA and TVLQR calculation
    return settings.initialAngle + (u * (settings.finalAngle - settings.initialAngle));
}

float lockHeading(const LockHeadingSetting& settings, const Point& coordinate) {
    float displacementX = settings.target.x - coordinate.x;
    float displacementY = settings.target.y - coordinate.y;

    if (std::hypot(displacementX, displacementY) < 1e-6f) {
        throw std::domain_error("Lock heading is undefined when the robot is at the lock target.");
    }

    return std::atan2(displacementY, displacementX);
}

// calculates derivatives of atan2(direction.y, direction.x)
static EvaluatedHeading evaluateDirectionHeading(float angle, const Point& direction, const Point& first, const Point& second) {
    const double x = direction.x;
    const double y = direction.y;
    const double dx = first.x;
    const double dy = first.y;
    const double ddx = second.x;
    const double ddy = second.y;

    const double normSquared = x * x + y * y;
    const double crossFirst = x * dy - y * dx;
    const double crossSecond = x * ddy - y * ddx;
    const double dotFirst = x * dx + y * dy;

    return {
        angle,
        static_cast<float>(crossFirst / normSquared),
        static_cast<float>(crossSecond / normSquared
            - 2.0 * dotFirst * crossFirst / (normSquared * normSquared))
    };
}

// evaluates tangent heading and its derivatives
EvaluatedHeading evaluateTangentHeading(const EvaluatedSpline& sample, const TangentHeadingSetting& setting) {
    const Point& direction = sample.values[1];
    const float angle = tangentHeading(setting, direction.x, direction.y);

    return evaluateDirectionHeading(angle, direction, sample.values[2], sample.values[3]);
}

// evaluates lock heading and its derivatives
EvaluatedHeading evaluateLockHeading(const EvaluatedSpline& sample, const LockHeadingSetting& setting) {
    const Point& position = sample.values[0];
    const Point& first = sample.values[1];
    const Point& second = sample.values[2];
    const float angle = lockHeading(setting, position);
    const Point direction{setting.target.x - position.x, setting.target.y - position.y};

    return evaluateDirectionHeading(
        angle, direction, Point{-first.x, -first.y}, Point{-second.x, -second.y});
}
