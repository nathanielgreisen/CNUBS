#pragma once

#include "editor/motion/QuarticCNUBS.hpp"
#include <vector>

namespace cnubs {

/**
 * @brief High-resolution arc-length lookup table and numerical inverter.
 *
 * Provides fast and accurate conversion between curve parameter u and
 * physical trajectory arc length s (in inches).
 */
class ArcLengthTable {
public:
    explicit ArcLengthTable(int resolution = 1000);

    void build(const QuarticCNUBS& curve);

    [[nodiscard]] double totalLength() const noexcept { return m_totalLength; }
    [[nodiscard]] double uAtArcLength(double s) const;
    [[nodiscard]] double arcLengthAt(double u) const;
    [[nodiscard]] int resolution() const noexcept { return m_resolution; }

private:
    int m_resolution;
    double m_uMin{0.0};
    double m_uMax{1.0};
    double m_totalLength{0.0};
    std::vector<double> m_uTable;
    std::vector<double> m_sTable;
};

} // namespace cnubs
