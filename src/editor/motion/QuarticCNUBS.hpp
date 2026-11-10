#pragma once

#include "editor/motion/Vec2.hpp"
#include "CNUBS/pathing.h"
#include <vector>
#include <array>
#include <string>
#include <algorithm>

namespace cnubs {

/**
 * @brief Result structure for validating CNUBS parameters.
 */
struct ValidationResult {
    bool valid{true};
    std::string errorMessage;

    explicit operator bool() const noexcept { return valid; }
};

/**
 * @brief Evaluated sample point along the CNUBS curve.
 */
struct CNUBSSample {
    int index{0};
    double u{0.0};
    Vec2 position{0.0, 0.0};
    Vec2 velocity{0.0, 0.0};      // C'(u)
    Vec2 acceleration{0.0, 0.0};  // C''(u)
    Vec2 jerk{0.0, 0.0};          // C'''(u)
    Vec2 unitTangent{0.0, 0.0};
    double headingRad{0.0};       // atan2(dy, dx)
    double headingDeg{0.0};       // degrees [-180, 180]
    double curvature{0.0};        // signed planar curvature (1/inch)
    double cumulativeArcLength{0.0};
};

/**
 * @brief Quartic (degree 4) Clamped Non-Uniform B-Spline (CNUBS).
 *
 * Editor adapter for the motion library. Keeps editing, validation, higher
 * derivatives and arc-length tools used by the visualizer. Motion coordinates
 * and knots are converted to floats, with the parameter domain mapped to [0, 1].
 */
class QuarticCNUBS {
public:
    static constexpr int Degree = 4;
    static constexpr double KnotEpsilon = 1e-11;

    QuarticCNUBS();
    QuarticCNUBS(std::vector<Vec2> points, std::vector<double> knots);

    void setControlPoints(std::vector<Vec2> points);
    void setKnots(std::vector<double> knots);

    [[nodiscard]] const std::vector<Vec2>& controlPoints() const noexcept { return m_controlPoints; }
    [[nodiscard]] const std::vector<double>& knots() const noexcept { return m_knots; }

    [[nodiscard]] int pointCount() const noexcept { return static_cast<int>(m_controlPoints.size()); }
    [[nodiscard]] int knotCount() const noexcept { return static_cast<int>(m_knots.size()); }
    [[nodiscard]] int interiorKnotCount() const noexcept {
        return (pointCount() >= 5) ? (pointCount() - 5) : 0;
    }

    [[nodiscard]] double domainMin() const noexcept;
    [[nodiscard]] double domainMax() const noexcept;

    [[nodiscard]] bool isValid() const;
    [[nodiscard]] ValidationResult validate() const;

    [[nodiscard]] Vec2 evaluate(double u) const;
    [[nodiscard]] Vec2 derivative(double u, int order) const;
    [[nodiscard]] double curvature(double u) const;
    [[nodiscard]] Vec2 unitTangent(double u) const;
    [[nodiscard]] double headingRad(double u) const;
    [[nodiscard]] double headingDeg(double u) const;

    [[nodiscard]] double approximateArcLength(double u0, double u1, int steps = 100) const;
    [[nodiscard]] double totalArcLength(int steps = 200) const;

    [[nodiscard]] std::vector<CNUBSSample> sampleByParameter(int intervals) const;
    [[nodiscard]] std::vector<CNUBSSample> sampleByArcLength(int intervals, int lookupResolution = 1000) const;

    /**
     * @brief Inserts a knot at parameter u using Boehm's algorithm.
     * Preserves exact curve geometry while adding a new control point.
     * @return true if insertion succeeded, false otherwise.
     */
    bool insertKnot(double u);

    /**
     * @brief Evaluates all B-spline basis functions N_{i,4}(u).
     * Used for basis inspection and partition-of-unity verification.
     */
    [[nodiscard]] std::vector<double> evaluateBasisFunctions(double u) const;

    /**
     * @brief Evaluates sum of all basis functions at u (should be exactly 1.0).
     */
    [[nodiscard]] double basisSum(double u) const;

    /**
     * @brief Finds the knot span index k such that u_k <= u < u_{k+1}.
     */
    [[nodiscard]] int findSpan(double u) const;

    /**
     * @brief Finds the closest parameter u to a query point using coarse search + 1D refinement.
     */
    [[nodiscard]] double findClosestParameter(const Vec2& queryPoint, int coarseSamples = 100) const;

private:
    std::vector<Vec2> m_controlPoints;
    std::vector<double> m_knots;

    std::vector<Point> m_motionPoints; // Millimeters; editor control points are inches.
    std::vector<float> m_motionKnots;
    void refreshMotionData();
    [[nodiscard]] float motionParameter(double u) const;
};

} // namespace cnubs
