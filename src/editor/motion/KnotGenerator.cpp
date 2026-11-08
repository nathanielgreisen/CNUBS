#include "editor/motion/KnotGenerator.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>

namespace cnubs {

std::vector<double> KnotGenerator::generateOpenUniform(int pointCount, double uMin, double uMax) {
    if (pointCount < 5) {
        return {};
    }

    const int knotCount = pointCount + 5;
    std::vector<double> knots(knotCount, uMin);

    // Endpoint multiplicity 5 at the beginning: indices 0..4 = uMin
    // Endpoint multiplicity 5 at the end: indices pointCount..pointCount+4 = uMax
    for (int i = pointCount; i < knotCount; ++i) {
        knots[i] = uMax;
    }

    // Interior knots: count = pointCount - 5
    const int interiorCount = pointCount - 5;
    if (interiorCount > 0) {
        const double step = (uMax - uMin) / (interiorCount + 1);
        for (int i = 1; i <= interiorCount; ++i) {
            knots[4 + i] = uMin + i * step;
        }
    }

    return knots;
}

std::vector<double> KnotGenerator::generateChordLength(
    const std::vector<Vec2>& points,
    double uMin,
    double uMax
) {
    const int n = static_cast<int>(points.size());
    if (n < 5) {
        return {};
    }

    // Control polygon cumulative chord lengths
    std::vector<double> chordParams(n, 0.0);
    double totalChord = 0.0;
    for (int i = 0; i < n - 1; ++i) {
        totalChord += points[i].distanceTo(points[i + 1]);
        chordParams[i + 1] = totalChord;
    }

    if (totalChord < 1e-12) {
        return generateOpenUniform(n, uMin, uMax);
    }

    // Normalize chord parameters to [0, 1]
    for (int i = 0; i < n; ++i) {
        chordParams[i] /= totalChord;
    }

    const int knotCount = n + 5;
    std::vector<double> knots(knotCount, uMin);
    for (int i = n; i < knotCount; ++i) {
        knots[i] = uMax;
    }

    const int interiorCount = n - 5;
    const int degree = 4;
    const double span = uMax - uMin;

    // de Boor knot averaging formula for quartic B-splines:
    // v_k = 1/p * sum_{j=k}^{k+p-1} t_j for k = 1 .. n - 5
    // with knot index in array being 4 + k
    for (int k = 1; k <= interiorCount; ++k) {
        double sum = 0.0;
        for (int j = k; j < k + degree; ++j) {
            sum += chordParams[j];
        }
        double normKnot = sum / static_cast<double>(degree);
        knots[4 + k] = uMin + normKnot * span;
    }

    // Ensure strict monotonicity for simple interior knots
    constexpr double minEps = 1e-5;
    for (int i = 5; i < n; ++i) {
        if (knots[i] <= knots[i - 1] + minEps) {
            knots[i] = knots[i - 1] + minEps;
        }
    }
    // Backward pass to ensure inside domain
    if (n > 5 && knots[n - 1] >= uMax - minEps) {
        knots[n - 1] = uMax - minEps;
        for (int i = n - 2; i >= 5; --i) {
            if (knots[i] >= knots[i + 1] - minEps) {
                knots[i] = knots[i + 1] - minEps;
            }
        }
    }

    return knots;
}

std::vector<double> KnotGenerator::normalizeToZeroOne(const std::vector<double>& knots) {
    if (knots.size() < 10) return knots;
    double uMin = knots[4];
    double uMax = knots[knots.size() - 5];
    double range = uMax - uMin;
    if (range < 1e-12) return knots;

    std::vector<double> normalized = knots;
    for (double& val : normalized) {
        val = (val - uMin) / range;
    }
    for (int i = 0; i <= 4; ++i) normalized[i] = 0.0;
    for (size_t i = normalized.size() - 5; i < normalized.size(); ++i) normalized[i] = 1.0;
    return normalized;
}

std::vector<double> KnotGenerator::assembleClampedKnots(
    double uMin,
    double uMax,
    const std::vector<double>& interiorKnots
) {
    std::vector<double> knots;
    knots.reserve(10 + interiorKnots.size());
    for (int i = 0; i < 5; ++i) knots.push_back(uMin);
    for (double ik : interiorKnots) knots.push_back(ik);
    for (int i = 0; i < 5; ++i) knots.push_back(uMax);
    return knots;
}

std::vector<double> KnotGenerator::extractInteriorKnots(const std::vector<double>& knots) {
    if (knots.size() <= 10) return {};
    return std::vector<double>(knots.begin() + 5, knots.end() - 5);
}

} // namespace cnubs
