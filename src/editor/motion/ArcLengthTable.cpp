#include "editor/motion/ArcLengthTable.hpp"
#include <algorithm>
#include <cmath>

namespace cnubs {

ArcLengthTable::ArcLengthTable(int resolution)
    : m_resolution(std::max(resolution, 100)) {}

void ArcLengthTable::build(const QuarticCNUBS& curve) {
    if (!curve.isValid()) {
        m_totalLength = 0.0;
        m_uTable.clear();
        m_sTable.clear();
        return;
    }

    m_uMin = curve.domainMin();
    m_uMax = curve.domainMax();

    m_uTable.resize(m_resolution + 1);
    m_sTable.resize(m_resolution + 1);

    m_uTable[0] = m_uMin;
    m_sTable[0] = 0.0;

    const double du = (m_uMax - m_uMin) / m_resolution;
    double currentS = 0.0;
    Vec2 prevP = curve.evaluate(m_uMin);

    for (int i = 1; i <= m_resolution; ++i) {
        double u = (i == m_resolution) ? m_uMax : (m_uMin + i * du);
        Vec2 p = curve.evaluate(u);
        currentS += p.distanceTo(prevP);
        prevP = p;

        m_uTable[i] = u;
        m_sTable[i] = currentS;
    }

    m_totalLength = currentS;
}

double ArcLengthTable::uAtArcLength(double s) const {
    if (m_sTable.empty()) return m_uMin;
    if (s <= 0.0) return m_uMin;
    if (s >= m_totalLength) return m_uMax;

    auto it = std::lower_bound(m_sTable.begin(), m_sTable.end(), s);
    int idx = static_cast<int>(std::distance(m_sTable.begin(), it));

    if (idx == 0) return m_uTable[0];
    if (idx >= static_cast<int>(m_sTable.size())) return m_uTable.back();

    double sA = m_sTable[idx - 1];
    double sB = m_sTable[idx];
    double uA = m_uTable[idx - 1];
    double uB = m_uTable[idx];

    double frac = (sB > sA) ? ((s - sA) / (sB - sA)) : 0.0;
    return uA + frac * (uB - uA);
}

double ArcLengthTable::arcLengthAt(double u) const {
    if (m_uTable.empty()) return 0.0;
    if (u <= m_uMin) return 0.0;
    if (u >= m_uMax) return m_totalLength;

    auto it = std::lower_bound(m_uTable.begin(), m_uTable.end(), u);
    int idx = static_cast<int>(std::distance(m_uTable.begin(), it));

    if (idx == 0) return 0.0;
    if (idx >= static_cast<int>(m_uTable.size())) return m_totalLength;

    double uA = m_uTable[idx - 1];
    double uB = m_uTable[idx];
    double sA = m_sTable[idx - 1];
    double sB = m_sTable[idx];

    double frac = (uB > uA) ? ((u - uA) / (uB - uA)) : 0.0;
    return sA + frac * (sB - sA);
}

} // namespace cnubs
