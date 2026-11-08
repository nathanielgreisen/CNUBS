#pragma once

#include "editor/motion/Vec2.hpp"
#include <vector>
#include <string>

namespace cnubs {

enum class KnotMode {
    ManualNonUniform,
    ChordLength,
    OpenUniform
};

[[nodiscard]] inline std::string knotModeToString(KnotMode mode) {
    switch (mode) {
        case KnotMode::ManualNonUniform: return "Manual Non-Uniform";
        case KnotMode::ChordLength:     return "Chord-Length Generated";
        case KnotMode::OpenUniform:     return "Open-Uniform Baseline";
    }
    return "Unknown";
}

[[nodiscard]] inline KnotMode stringToKnotMode(const std::string& str) {
    if (str == "ChordLength" || str == "Chord-Length Generated") return KnotMode::ChordLength;
    if (str == "OpenUniform" || str == "Open-Uniform Baseline") return KnotMode::OpenUniform;
    return KnotMode::ManualNonUniform;
}

class KnotGenerator {
public:
    /**
     * @brief Generates clamped open-uniform knot vector.
     * @param pointCount Number of control points N >= 5.
     * @param uMin Domain start (default 0.0).
     * @param uMax Domain end (default 1.0).
     */
    static std::vector<double> generateOpenUniform(
        int pointCount,
        double uMin = 0.0,
        double uMax = 1.0
    );

    /**
     * @brief Generates non-uniform knots based on control polygon chord lengths.
     * Uses de Boor knot averaging over cumulative chord parameters.
     */
    static std::vector<double> generateChordLength(
        const std::vector<Vec2>& points,
        double uMin = 0.0,
        double uMax = 1.0
    );

    /**
     * @brief Normalizes an existing knot vector to domain [0, 1].
     */
    static std::vector<double> normalizeToZeroOne(const std::vector<double>& knots);

    /**
     * @brief Reconstructs full knot vector from domain endpoints and interior knots.
     */
    static std::vector<double> assembleClampedKnots(
        double uMin,
        double uMax,
        const std::vector<double>& interiorKnots
    );

    /**
     * @brief Extracts interior knots from a clamped knot vector.
     */
    static std::vector<double> extractInteriorKnots(const std::vector<double>& knots);
};

} // namespace cnubs
