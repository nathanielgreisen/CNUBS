#pragma once

#include "editor/motion/Vec2.hpp"
#include "CNUBS/CNUBS.h"

namespace cnubs {

inline constexpr double MillimetersPerInch = 25.4;

// Editor documents use inches; the reusable motion API uses millimeters.
inline Point toMotionPoint(const Vec2& inches) {
    return {static_cast<float>(inches.x * MillimetersPerInch),
            static_cast<float>(inches.y * MillimetersPerInch)};
}

inline Vec2 fromMotionPoint(const Point& millimeters) {
    return {millimeters.x / MillimetersPerInch,
            millimeters.y / MillimetersPerInch};
}

} // namespace cnubs
