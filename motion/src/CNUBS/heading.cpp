#include "heading.h"
#include <cmath>
#include <type_traits>
#include <stdexcept>

// TODO: eventually we will want to be able to swtich heading modes within a spline 

const constexpr float pi = 3.14159265358979323846f;

float calculateHeading(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& settings, float u, const Point& coordinate) {
    return std::visit([u, &coordinate, &controlPoints, &knots](const auto& value) -> float {
        using T = std::decay_t<decltype(value)>;

        if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
            return constantHeading(value);
        } else if constexpr (std::is_same_v<T, TangantHeadingSetting>) {
            Point derivative = elaluateDerivative(controlPoints, knots, u);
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
    float angle = std::atan2(dydu, dxdu) * 180.0f / pi;

    if (std::hypot(dxdu, dydu) < 1e-6f) {
        throw std::domain_error("Tangent heading is undefined. The curve derivative is zero.");
    }

    return angle + settings.offset;
}

float linearHeading(const LinearHeadingSetting& settings, float u) {
    // angle is purposefully unwrapped for TOPP-RA and TVLQR calcuations 
    return settings.initialAngle + (u * (settings.finalAngle - settings.initialAngle));
}

float lockHeading(const LockHeadingSetting& settings, const Point& coordinate) {
    float displacementX = settings.target.x - coordinate.x;
    float displacementY = settings.target.y - coordinate.y;

    if (std::hypot(displacementX, displacementY) < 1e-6f) {
        throw std:: domain_error("Lock heading is undefined. Position cannot be lock target coordinate.");
    }

    return std::atan2(displacementY, displacementX) * 180.0f / pi;
}