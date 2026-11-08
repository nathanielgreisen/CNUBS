#pragma once

#include "editor/motion/Vec2.hpp"
#include <cmath>

namespace cnubs {

/**
 * @brief Encapsulates 12-foot x 12-foot field coordinates to scene coordinates mapping.
 *
 * Field Coordinate System (Mathematical):
 * - Center is (0.0 in, 0.0 in)
 * - Width = 144 in, Height = 144 in
 * - Left = -72 in, Right = +72 in
 * - Bottom = -72 in, Top = +72 in
 * - Positive x points RIGHT.
 * - Positive y points UP.
 *
 * Scene Coordinate System:
 * - Center is (0.0, 0.0)
 * - Positive x points RIGHT.
 * - Positive y points DOWN.
 */
class FieldTransform {
public:
    static constexpr double FieldSizeInches = 144.0;
    static constexpr double HalfFieldInches = 72.0;
    static constexpr double CellSizeInches = 24.0;
    static constexpr int GridCellCount = 6;

    /**
     * @brief Transforms field coordinate (x right, y up) to scene coordinate (x right, y down).
     */
    [[nodiscard]] static constexpr Vec2 fieldToScene(const Vec2& fieldPt) noexcept {
        return {fieldPt.x, -fieldPt.y};
    }

    /**
     * @brief Transforms scene coordinate (x right, y down) to field coordinate (x right, y up).
     */
    [[nodiscard]] static constexpr Vec2 sceneToField(const Vec2& scenePt) noexcept {
        return {scenePt.x, -scenePt.y};
    }

    /**
     * @brief Snaps a field coordinate to the specified grid interval in inches.
     */
    [[nodiscard]] static Vec2 snapToGrid(const Vec2& fieldPt, double snapIntervalInches) noexcept {
        if (snapIntervalInches <= 0.0) {
            return fieldPt;
        }
        double snappedX = std::round(fieldPt.x / snapIntervalInches) * snapIntervalInches;
        double snappedY = std::round(fieldPt.y / snapIntervalInches) * snapIntervalInches;
        return {snappedX, snappedY};
    }

    /**
     * @brief Tests whether the point is strictly inside the 12-by-12-foot field boundary.
     */
    [[nodiscard]] static bool isWithinField(const Vec2& fieldPt, double tolerance = 1e-6) noexcept {
        return (fieldPt.x >= -HalfFieldInches - tolerance &&
                fieldPt.x <=  HalfFieldInches + tolerance &&
                fieldPt.y >= -HalfFieldInches - tolerance &&
                fieldPt.y <=  HalfFieldInches + tolerance);
    }
};

} // namespace cnubs
