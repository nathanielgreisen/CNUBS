#include "heading.h"
#include <cmath>
#include <type_traits>
#include <stdexcept>

// TODO: Allow switching heading modes within a spline

// All angles are computed and used in radians
float calculateHeading(const EvaluatedSpline& sample, const HeadingSettings& settings) {
    return std::visit([&sample](const auto& value) -> float {
        using T = std::decay_t<decltype(value)>;

        if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
            return constantHeading(value);
        } else if constexpr (std::is_same_v<T, TangentHeadingSetting>) {
            const Point& derivative = sample.values[1];
            return tangentHeading(value, derivative.x, derivative.y);
        } else if constexpr (std::is_same_v<T, LinearHeadingSetting>) {
            return linearHeading(value, sample.u);
        } else if constexpr (std::is_same_v<T, LockHeadingSetting>) {
            return lockHeading(value, sample.values[0]);
        } 
    }, settings);
}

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
        throw std::domain_error("Lock heading is undefined. Position cannot be the lock target coordinate.");
    }

    return std::atan2(displacementY, displacementX);
}

// Calculates derivatives of atan2(direction.y, direction.x).
static HeadingDerivatives directionHeadingDerivatives(const Point& direction, const Point& first, const Point& second, const Point& third) {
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
    const double normFirst = 2.0 * dotFirst;
    const double normSecond = 2.0 * (dx*dx + dy*dy + x*ddx + y*ddy);
    const double crossThird = dx*ddy - dy*ddx + x*third.y - y*third.x;
    const double headingThird = crossThird/normSquared - 2.0*crossSecond*normFirst/(normSquared*normSquared)
        - crossFirst*normSecond/(normSquared*normSquared)
        + 2.0*crossFirst*normFirst*normFirst/(normSquared*normSquared*normSquared);

    return {static_cast<float>(crossFirst / normSquared), static_cast<float>(crossSecond / normSquared 
        - 2.0 * dotFirst * crossFirst / (normSquared * normSquared)), static_cast<float>(headingThird)};
}

HeadingDerivatives evaluateHeadingDerivatives(const EvaluatedSpline& sample, const HeadingSettings& settings) {
    return std::visit([&](const auto& value) -> HeadingDerivatives {
        using T = std::decay_t<decltype(value)>;

        if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
            return {0.0f, 0.0f};
        } else if constexpr (std::is_same_v<T, LinearHeadingSetting>) {
            return {value.finalAngle - value.initialAngle, 0.0f};
        } else if constexpr (std::is_same_v<T, TangentHeadingSetting>) {
            const Point& first = sample.values[1];
            const Point& second = sample.values[2];
            const Point& third = sample.values[3];

            return directionHeadingDerivatives(first, second, third, sample.values[4]);
        } else if constexpr (std::is_same_v<T, LockHeadingSetting>) {
            const Point& first = sample.values[1];
            const Point& second = sample.values[2];
            
            const Point direction{
                value.target.x - sample.values[0].x,
                value.target.y - sample.values[0].y
            };

            return directionHeadingDerivatives(direction, Point{-first.x, -first.y}, Point{-second.x, -second.y},
                Point{-sample.values[3].x, -sample.values[3].y});
        }
    }, settings);
}

float unwrapHeading(float heading, float previousHeading) {
    return previousHeading + std::remainder(heading - previousHeading, 2.0f * pi);
}
