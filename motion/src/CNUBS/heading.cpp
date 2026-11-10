#include "heading.h"
#include <cmath>
#include <type_traits>
#include <stdexcept>

// TODO: Allow switching heading modes within a spline

// All angles are computed and used in radians

float calculateHeading(const std::vector<Point>& controlPoints, const std::vector<float>& knots, 
    const HeadingSettings& settings, float u, const Point& coordinate) {
    return std::visit([u, &coordinate, &controlPoints, &knots](const auto& value) -> float {
        using T = std::decay_t<decltype(value)>;

        if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
            return constantHeading(value);
        } else if constexpr (std::is_same_v<T, TangantHeadingSetting>) {
            Point derivative = evaluatePositionDerivatives(controlPoints, knots, u, 1);
            return tangentHeading(value, derivative.x, derivative.y);
        } else if constexpr (std::is_same_v<T, LinearHeadingSetting>) {
            return linearHeading(value, u);
        } else if constexpr (std::is_same_v<T, LockHeadingSetting>) {
            return lockHeading(value, coordinate);
        } 
    }, settings);
}

float constantHeading(const ConstantHeadingSetting& settings) {
    return settings.angle;
}

float tangentHeading(const TangantHeadingSetting& settings, float dxdu, float dydu) {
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
static HeadingDerivatives directionHeadingDerivatives(const Point& direction, const Point& first, const Point& second) {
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

    return {static_cast<float>(crossFirst / normSquared), static_cast<float>(crossSecond / normSquared 
        - 2.0 * dotFirst * crossFirst / (normSquared * normSquared))};
}

HeadingDerivatives evaluateHeadingDerivatives(const std::vector<Point>& controlPoints, const std::vector<float>& knots, 
    const HeadingSettings& settings, float u, const Point& coordinate) {
        return std::visit([&](const auto& value) -> HeadingDerivatives {
                using T = std::decay_t<decltype(value)>;

                if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
                    return {0.0f, 0.0f};
                } else if constexpr (std::is_same_v<T, LinearHeadingSetting>) {
                    return {value.finalAngle - value.initialAngle, 0.0f};
                } else if constexpr (std::is_same_v<T, TangantHeadingSetting>) {
                    const Point first = evaluatePositionDerivatives(controlPoints, knots, u, 1);
                    const Point second = evaluatePositionDerivatives(controlPoints, knots, u, 2);
                    const Point third = evaluatePositionDerivatives(controlPoints, knots, u, 3);

                    return directionHeadingDerivatives(first, second, third);
                } else if constexpr (std::is_same_v<T, LockHeadingSetting>) {
                    const Point first = evaluatePositionDerivatives(controlPoints, knots, u, 1);
                    const Point second = evaluatePositionDerivatives(controlPoints, knots, u, 2);
                    
                    const Point direction{
                        value.target.x - coordinate.x,
                        value.target.y - coordinate.y
                    };

                    return directionHeadingDerivatives(direction, Point{-first.x, -first.y}, Point{-second.x, -second.y});
                }
            }, settings
        );
    }
