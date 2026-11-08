#pragma once
#include "CNUBS.h"
#include <variant>

enum class HeadingType {
    ConstantHeading,
    TangentHeading,
    LinearHeading,
    LockHeading    
};

struct ConstantHeadingSetting {
    float angle;
};

struct LinearHeadingSetting {
    float initialAngle;
    float finalAngle;
};

struct TangantHeadingSetting {
    float offset = 0.0f; // is optional
};

struct LockHeadingSetting {
    Point target;
};

using HeadingSettings = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    TangantHeadingSetting,
    LockHeadingSetting
>;

float calculateHeading(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& settings, float u, const Point& coordinate);
float constantHeading(const ConstantHeadingSetting& settings);
float tangentHeading(const TangantHeadingSetting& settings, float dxdu, float dydu);
float linearHeading(const LinearHeadingSetting& settings, float u);
float lockHeading(const LockHeadingSetting& settings, const Point& coordinate);