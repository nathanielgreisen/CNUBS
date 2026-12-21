#pragma once
#include "CNUBS.h"
#include <variant>

struct EvaluatedHeading {
    double angle;  // radians
    double first;  // radians per global u
    double second; // radians per global u squared
};

// all angles are converted to radians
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
    Point target; // fixed field position in millimeters
};

using HeadingSettings = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    TangentHeadingSetting,
    LockHeadingSetting
>;

float constantHeading(const ConstantHeadingSetting& settings);
float tangentHeading(const TangentHeadingSetting& settings, float dxdu, float dydu);
float linearHeading(const LinearHeadingSetting& settings, float u);
float lockHeading(const LockHeadingSetting& settings, const Point& coordinate);
EvaluatedHeading evaluateTangentHeading(const EvaluatedSpline& sample, const TangentHeadingSetting& setting);
EvaluatedHeading evaluateLockHeading(const EvaluatedSpline& sample, const LockHeadingSetting& setting);
