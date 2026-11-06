#include "heading.h"
#include <cmath>
#include <numbers>
#include <type_traits>

float calculateHeading(const HeadingSettings& settings, float u, const Point& coordinate = Point{0.0f, 0.0f}) {
    return std::visit([u, &coordinate](const auto& value) -> float {
        using T = std::decay_t<decltype(value)>;

        if constexpr (std::is_same_v<T, ConstantHeadingSetting>) {
            return constantHeading(value);
        } else if constexpr (std::is_same_v<T, TangantHeadingSetting>) {
            return tangentHeading(value, 0, 0);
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

float tangentHeading(const ConstantHeadingSetting& settings, float dxdu, float dydu) {
    // TODO: we need derivatives from C(u) equation 
    return 0;
}

float linearHeading(const LinearHeadingSetting& settings, float u) {
    // FIXME: add shortest-turn behavior
    return settings.initialAngle + (u * (settings.finalAngle - settings.initialAngle));
}

float lockHeading(const LockHeadingSetting& settings, const Point& coordinate) {
    float displacementX = settings.target.x - coordinate.x;
    float displacementY = settings.target.y - coordinate.y;

    return std::atan2(displacementY, displacementX) * 180.0f / std::numbers::pi_v<float>;
}