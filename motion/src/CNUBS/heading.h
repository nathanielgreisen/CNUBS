#pragma once
#include "CNUBS.h"
#include <variant>

enum class HeadingType {
    ConstantHeading,
    TangentHeading,
    LinearHeading,
    LockHeading    
};

struct HeadingDerivatives {
    float first; // radians per u
    float second; // radians per u²
};

// All angles are converted to radians
const constexpr float pi = 3.14159265358979323846f;
constexpr float degreesToRadians(float degrees) {
    return degrees * pi / 180.0f;
}

struct ConstantHeadingSetting {
    float angle;

    ConstantHeadingSetting(float angleDegrees) : angle(degreesToRadians(angleDegrees)) {}
};

struct LinearHeadingSetting {
    float initialAngle;
    float finalAngle;

    LinearHeadingSetting(float initialDegrees, float finalDegrees) : initialAngle(degreesToRadians(initialDegrees)), finalAngle(degreesToRadians(finalDegrees)) {}
};

struct TangentHeadingSetting {
    float offset; // is optional

    TangentHeadingSetting(float offsetDegrees = 0.0f) : offset(degreesToRadians(offsetDegrees)) {}
};

struct LockHeadingSetting {
    Point target; // Fixed field position in millimeters
};

using HeadingSettings = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    TangentHeadingSetting,
    LockHeadingSetting
>;

float calculateHeading(const std::vector<Point>& controlPoints, const std::vector<float>& knots, 
    const HeadingSettings& settings, float u, const Point& coordinate);
float constantHeading(const ConstantHeadingSetting& settings);
float tangentHeading(const TangentHeadingSetting& settings, float dxdu, float dydu);
float linearHeading(const LinearHeadingSetting& settings, float u);
float lockHeading(const LockHeadingSetting& settings, const Point& coordinate);
HeadingDerivatives evaluateHeadingDerivatives(const std::vector<Point>& controlPoints, const std::vector<float>& knots, 
    const HeadingSettings& settings, float u, const Point& coordinate);
