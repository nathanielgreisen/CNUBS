#include "editor/motion/QuarticCNUBS.hpp"
#include "editor/motion/MotionUnits.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <cassert>

namespace cnubs {

QuarticCNUBS::QuarticCNUBS() {
    // Sensible default 5-point spline near field center
    m_controlPoints = {
        {-48.0,   0.0},
        {-24.0,  24.0},
        {  0.0,   0.0},
        { 24.0, -24.0},
        { 48.0,   0.0}
    };
    m_knots = {
        0.0, 0.0, 0.0, 0.0, 0.0,
        1.0, 1.0, 1.0, 1.0, 1.0
    };
    refreshMotionData();
}

QuarticCNUBS::QuarticCNUBS(std::vector<Vec2> points, std::vector<double> knots)
    : m_controlPoints(std::move(points)), m_knots(std::move(knots)) { refreshMotionData(); }

void QuarticCNUBS::setControlPoints(std::vector<Vec2> points) {
    m_controlPoints = std::move(points);
    refreshMotionData();
}

void QuarticCNUBS::setKnots(std::vector<double> knots) {
    m_knots = std::move(knots);
    refreshMotionData();
}

double QuarticCNUBS::domainMin() const noexcept {
    if (m_knots.size() >= 5) {
        return m_knots[Degree];
    }
    return 0.0;
}

double QuarticCNUBS::domainMax() const noexcept {
    if (m_knots.size() >= 5 && m_controlPoints.size() >= 5) {
        const auto n = m_controlPoints.size();
        if (n < m_knots.size()) {
            return m_knots[n];
        }
    }
    return 1.0;
}

bool QuarticCNUBS::isValid() const {
    return validate().valid;
}

ValidationResult QuarticCNUBS::validate() const {
    const auto n = m_controlPoints.size();
    if (n < 5) {
        return {false, "A quartic (degree-4) CNUBS requires at least 5 control points (p + 1 = 5). Current points: " + std::to_string(n)};
    }

    const auto requiredKnots = n + 5;
    if (m_knots.size() != requiredKnots) {
        return {false, "Knot count mismatch: expected N + 5 = " + std::to_string(requiredKnots) +
                       ", but found " + std::to_string(m_knots.size())};
    }

    for (size_t i = 0; i < n; ++i) {
        if (!m_controlPoints[i].isFinite()) {
            return {false, "Control point P_" + std::to_string(i) + " contains non-finite coordinates"};
        }
    }

    for (size_t i = 0; i < m_knots.size(); ++i) {
        if (!std::isfinite(m_knots[i])) {
            return {false, "Knot u[" + std::to_string(i) + "] must be finite"};
        }
    }

    for (size_t i = 0; i + 1 < m_knots.size(); ++i) {
        if (m_knots[i + 1] < m_knots[i] - KnotEpsilon) {
            return {false, "Knot vector must be non-decreasing: u[" + std::to_string(i + 1) +
                           "] (" + std::to_string(m_knots[i + 1]) + ") < u[" + std::to_string(i) +
                           "] (" + std::to_string(m_knots[i]) + ")"};
        }
    }

    const double u0 = m_knots[0];
    for (int i = 1; i <= Degree; ++i) {
        if (std::abs(m_knots[i] - u0) > KnotEpsilon) {
            return {false, "Clamped start requires multiplicity 5: knot u[" + std::to_string(i) +
                           "] differs from u[0]"};
        }
    }

    const double uEnd = m_knots[n + Degree];
    for (size_t i = n; i <= n + Degree; ++i) {
        if (std::abs(m_knots[i] - uEnd) > KnotEpsilon) {
            return {false, "Clamped end requires multiplicity 5: knot u[" + std::to_string(i) +
                           "] differs from u_end"};
        }
    }

    if (uEnd <= u0 + KnotEpsilon) {
        return {false, "Parameter domain is empty: domainMax (" + std::to_string(uEnd) +
                       ") <= domainMin (" + std::to_string(u0) + ")"};
    }

    // Check interior knots: must be strictly increasing and inside (u0, uEnd)
    for (size_t i = Degree + 1; i < n; ++i) {
        if (m_knots[i] <= m_knots[i - 1] + KnotEpsilon) {
            return {false, "Interior knots must be strictly increasing (simple): knot u[" +
                           std::to_string(i) + "] <= u[" + std::to_string(i - 1) + "]"};
        }
        if (m_knots[i] <= u0 + KnotEpsilon || m_knots[i] >= uEnd - KnotEpsilon) {
            return {false, "Interior knot u[" + std::to_string(i) + "] (" +
                           std::to_string(m_knots[i]) + ") is not strictly inside domain (" +
                           std::to_string(u0) + ", " + std::to_string(uEnd) + ")"};
        }
    }

    // Reject values that cannot be safely passed to the float motion API.
    for (const auto& point : m_motionPoints) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y))
            return {false, "Control point exceeds the motion library float range"};
    }
    if (m_motionKnots.size() != m_knots.size())
        return {false, "Invalid motion parameter domain"};
    for (size_t i = 1; i < m_knots.size(); ++i) {
        if (!std::isfinite(m_motionKnots[i]) ||
            (m_knots[i] > m_knots[i-1] && m_motionKnots[i] <= m_motionKnots[i-1]))
            return {false, "Knot spacing is too small for the motion library float precision"};
    }
    return {true, "Valid quartic CNUBS"};
}

int QuarticCNUBS::findSpan(double u) const {
    const int n = static_cast<int>(m_controlPoints.size());
    const double uMin = domainMin();
    const double uMax = domainMax();

    if (u <= uMin) {
        return Degree;
    }
    if (u >= uMax) {
        return n - 1;
    }

    // Binary search over interior spans [Degree, n - 1]
    auto it = std::upper_bound(m_knots.begin() + Degree, m_knots.begin() + n + 1, u);
    int span = static_cast<int>(std::distance(m_knots.begin(), it)) - 1;
    return std::clamp(span, Degree, n - 1);
}

void QuarticCNUBS::refreshMotionData() {
    m_motionPoints.clear();
    for (const auto& point : m_controlPoints)
        m_motionPoints.push_back(toMotionPoint(point));
    m_motionKnots.clear();
    const double start = domainMin(), length = domainMax() - start;
    if (length <= 0 || !std::isfinite(length)) return;
    for (double knot : m_knots)
        m_motionKnots.push_back(static_cast<float>((knot - start) / length));
}

float QuarticCNUBS::motionParameter(double u) const {
    return static_cast<float>(std::clamp((u - domainMin()) / (domainMax() - domainMin()), 0.0, 1.0));
}

Vec2 QuarticCNUBS::evaluate(double u) const {
    if (!std::isfinite(u) || m_motionPoints.size() < 5 || m_motionKnots.size() != m_motionPoints.size() + 5)
        return {};
    const auto point = evaluateSinglePoint(m_motionPoints, m_motionKnots, motionParameter(u));
    return fromMotionPoint(point);
}

Vec2 QuarticCNUBS::derivative(double u, int order) const {
    if (order <= 0) return evaluate(u);
    if (!std::isfinite(u) || order > 3 || m_motionPoints.size() < 5 || m_motionKnots.size() != m_motionPoints.size() + 5)
        return {};
    const double length = domainMax() - domainMin();
    if (order == 1) {
        const auto point = evaluatePositionDerivatives(m_motionPoints, m_motionKnots, motionParameter(u), 1);
        return fromMotionPoint(point) / length;
    }
    // The library exposes the first derivative. Derive the remaining control
    // polygons for the inspector's acceleration/jerk and evaluate them using it.
    auto points = m_motionPoints;
    auto knots = m_motionKnots;
    int degree = Degree;
    for (int step = 0; step < order; ++step) {
        std::vector<Point> next(points.size() - 1);
        for (size_t i = 0; i < next.size(); ++i) {
            const float denominator = knots[i + degree + 1] - knots[i + 1];
            const float scale = denominator != 0 ? static_cast<float>(degree) / denominator : 0;
            next[i] = {scale * (points[i+1].x - points[i].x), scale * (points[i+1].y - points[i].y)};
        }
        points = std::move(next);
        knots = std::vector<float>(knots.begin()+1, knots.end()-1);
        --degree;
    }
    const auto point = evaluateSinglePoint(points, knots, motionParameter(u), degree);
    return fromMotionPoint(point) / std::pow(length, order);
}

double QuarticCNUBS::curvature(double u) const {
    Vec2 vel = derivative(u, 1);
    Vec2 acc = derivative(u, 2);

    double speedSq = vel.lengthSquared();
    if (speedSq < 1e-12) {
        return 0.0; // Near-zero first-derivative magnitude: reported as 0 rather than dividing by zero
    }

    double speed = std::sqrt(speedSq);
    double cross = vel.cross(acc); // x' * y'' - y' * x''
    return cross / (speed * speedSq);
}

Vec2 QuarticCNUBS::unitTangent(double u) const {
    Vec2 vel = derivative(u, 1);
    return vel.normalized(1e-9);
}

double QuarticCNUBS::headingRad(double u) const {
    Vec2 vel = derivative(u, 1);
    if (vel.lengthSquared() < 1e-12) {
        return 0.0;
    }
    return std::atan2(vel.y, vel.x);
}

double QuarticCNUBS::headingDeg(double u) const {
    constexpr double radToDeg = 180.0 / 3.14159265358979323846;
    return headingRad(u) * radToDeg;
}

double QuarticCNUBS::approximateArcLength(double u0, double u1, int steps) const {
    if (steps < 2) steps = 2;
    if (u1 <= u0) return 0.0;

    // Composite Simpson's 3/8 or standard 1/3 rule on ||C'(u)||
    if (steps % 2 != 0) steps++; // Ensure even number of steps for Simpson's 1/3
    double h = (u1 - u0) / steps;

    double sum = derivative(u0, 1).length() + derivative(u1, 1).length();
    for (int i = 1; i < steps; ++i) {
        double u = u0 + i * h;
        double speed = derivative(u, 1).length();
        if (i % 2 == 0) {
            sum += 2.0 * speed;
        } else {
            sum += 4.0 * speed;
        }
    }
    return (h / 3.0) * sum;
}

double QuarticCNUBS::totalArcLength(int steps) const {
    return approximateArcLength(domainMin(), domainMax(), steps);
}

std::vector<CNUBSSample> QuarticCNUBS::sampleByParameter(int intervals) const {
    if (!isValid()) return {};
    if (intervals < 1) intervals = 1;
    const int count = intervals + 1;
    std::vector<CNUBSSample> samples;
    samples.reserve(count);

    const double u0 = domainMin();
    const double u1 = domainMax();
    const double du = (u1 - u0) / intervals;

    double accumulatedLength = 0.0;
    // Preserve the editor's intervals + 1 convention; the library takes a count.
    // Heading sections are applied by HeadingProfile after geometry sampling.
    const auto motionSamples = splinePointVector(m_motionPoints, m_motionKnots,
        ConstantHeadingSetting{0.0f}, count);
    Vec2 prevPos = evaluate(u0);

    for (int i = 0; i <= intervals; ++i) {
        double u = (i == intervals) ? u1 : (u0 + i * du);
        Vec2 pos = fromMotionPoint(motionSamples[i].position);
        Vec2 vel = derivative(u, 1);
        Vec2 acc = derivative(u, 2);
        Vec2 jrk = derivative(u, 3);
        Vec2 tan = vel.normalized(1e-9);

        if (i > 0) {
            accumulatedLength += pos.distanceTo(prevPos);
        }
        prevPos = pos;

        samples.push_back({
            i,
            u,
            pos,
            vel,
            acc,
            jrk,
            tan,
            headingRad(u),
            headingDeg(u),
            curvature(u),
            accumulatedLength
        });
    }

    return samples;
}

std::vector<CNUBSSample> QuarticCNUBS::sampleByArcLength(int intervals, int lookupResolution) const {
    if (intervals < 1) intervals = 1;
    if (lookupResolution < 100) lookupResolution = 1000;

    const double u0 = domainMin();
    const double u1 = domainMax();

    // Step 1: Build dense cumulative arc-length table
    std::vector<double> uTable(lookupResolution + 1);
    std::vector<double> sTable(lookupResolution + 1);

    uTable[0] = u0;
    sTable[0] = 0.0;
    const double du = (u1 - u0) / lookupResolution;

    double currentS = 0.0;
    Vec2 prevP = evaluate(u0);

    for (int j = 1; j <= lookupResolution; ++j) {
        double uj = (j == lookupResolution) ? u1 : (u0 + j * du);
        Vec2 pj = evaluate(uj);
        currentS += pj.distanceTo(prevP);
        prevP = pj;
        uTable[j] = uj;
        sTable[j] = currentS;
    }

    const double totalLength = currentS;
    const int count = intervals + 1;
    std::vector<CNUBSSample> samples;
    samples.reserve(count);

    for (int i = 0; i <= intervals; ++i) {
        double targetS = (static_cast<double>(i) / intervals) * totalLength;
        double u = u0;

        if (i == 0) {
            u = u0;
        } else if (i == intervals) {
            u = u1;
        } else {
            // Binary search in cumulative arc-length table
            auto it = std::lower_bound(sTable.begin(), sTable.end(), targetS);
            int idx = static_cast<int>(std::distance(sTable.begin(), it));
            if (idx == 0) {
                u = uTable[0];
            } else if (idx >= static_cast<int>(sTable.size())) {
                u = uTable.back();
            } else {
                double sA = sTable[idx - 1];
                double sB = sTable[idx];
                double uA = uTable[idx - 1];
                double uB = uTable[idx];
                double frac = (sB > sA) ? ((targetS - sA) / (sB - sA)) : 0.0;
                u = uA + frac * (uB - uA);
            }
        }

        Vec2 pos = evaluate(u);
        Vec2 vel = derivative(u, 1);
        Vec2 acc = derivative(u, 2);
        Vec2 jrk = derivative(u, 3);
        Vec2 tan = vel.normalized(1e-9);

        samples.push_back({
            i,
            u,
            pos,
            vel,
            acc,
            jrk,
            tan,
            headingRad(u),
            headingDeg(u),
            curvature(u),
            targetS
        });
    }

    return samples;
}

bool QuarticCNUBS::insertKnot(double u) {
    if (!std::isfinite(u) || !isValid()) {
        return false;
    }

    const double uMin = domainMin();
    const double uMax = domainMax();
    if (u <= uMin + KnotEpsilon || u >= uMax - KnotEpsilon) {
        return false; // Cannot insert at or beyond clamped boundaries
    }

    const int n = static_cast<int>(m_controlPoints.size());
    // Keep the simple-interior-knot invariant without changing the curve on failure.
    for (double knot : m_knots) {
        if (std::abs(u - knot) <= KnotEpsilon) return false;
    }
    const int k = findSpan(u);

    // Boehm's algorithm for B-spline knot insertion
    // New knot vector has size m_knots.size() + 1
    std::vector<double> newKnots;
    newKnots.reserve(m_knots.size() + 1);
    for (int i = 0; i <= k; ++i) {
        newKnots.push_back(m_knots[i]);
    }
    newKnots.push_back(u);
    for (size_t i = k + 1; i < m_knots.size(); ++i) {
        newKnots.push_back(m_knots[i]);
    }

    // New control points have size n + 1
    std::vector<Vec2> newPoints(n + 1);

    for (int i = 0; i <= k - Degree; ++i) {
        newPoints[i] = m_controlPoints[i];
    }

    for (int i = k - Degree + 1; i <= k; ++i) {
        double denom = m_knots[i + Degree] - m_knots[i];
        double alpha = (std::abs(denom) > 1e-14) ? ((u - m_knots[i]) / denom) : 0.0;
        newPoints[i] = (1.0 - alpha) * m_controlPoints[i - 1] + alpha * m_controlPoints[i];
    }

    for (int i = k + 1; i <= n; ++i) {
        newPoints[i] = m_controlPoints[i - 1];
    }

    m_controlPoints = std::move(newPoints);
    m_knots = std::move(newKnots);
    refreshMotionData();
    return true;
}

std::vector<double> QuarticCNUBS::evaluateBasisFunctions(double u) const {
    const int n = static_cast<int>(m_controlPoints.size());
    const int m = static_cast<int>(m_knots.size());
    if (n < 5 || m != n + 5) {
        return {};
    }

    std::vector<double> basis(n, 0.0);
    const float parameter = motionParameter(u);
    if (parameter == 1.0f) basis.back() = 1.0;
    else for (int i = 0; i < n; ++i)
        basis[i] = recursion(i, Degree, parameter, m_motionKnots);
    return basis;
}

double QuarticCNUBS::basisSum(double u) const {
    auto basis = evaluateBasisFunctions(u);
    double sum = 0.0;
    for (double b : basis) {
        sum += b;
    }
    return sum;
}

double QuarticCNUBS::findClosestParameter(const Vec2& queryPoint, int coarseSamples) const {
    if (coarseSamples < 20) coarseSamples = 50;

    const double u0 = domainMin();
    const double u1 = domainMax();
    const double step = (u1 - u0) / coarseSamples;

    double bestU = u0;
    double bestDistSq = evaluate(u0).distanceTo(queryPoint);
    bestDistSq *= bestDistSq;

    for (int i = 1; i <= coarseSamples; ++i) {
        double u = (i == coarseSamples) ? u1 : (u0 + i * step);
        double distSq = (evaluate(u) - queryPoint).lengthSquared();
        if (distSq < bestDistSq) {
            bestDistSq = distSq;
            bestU = u;
        }
    }

    // 1D Golden Section search refinement in [bestU - step, bestU + step]
    double a = std::max(u0, bestU - step);
    double b = std::min(u1, bestU + step);
    const double phi = (std::sqrt(5.0) - 1.0) / 2.0;

    double c = b - phi * (b - a);
    double d = a + phi * (b - a);
    double fc = (evaluate(c) - queryPoint).lengthSquared();
    double fd = (evaluate(d) - queryPoint).lengthSquared();

    for (int iter = 0; iter < 24; ++iter) {
        if (fc < fd) {
            b = d;
            d = c;
            fd = fc;
            c = b - phi * (b - a);
            fc = (evaluate(c) - queryPoint).lengthSquared();
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + phi * (b - a);
            fd = (evaluate(d) - queryPoint).lengthSquared();
        }
    }

    return (a + b) * 0.5;
}

} // namespace cnubs
