#include "CNUBS.h"
#include <algorithm>
#include <vector>
#include <utility>

// Evaluates one (x, y) point (in millimeters) for a specific u value
Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree) {
    Point resultPosition{0.0f, 0.0f};

    // return endpoint
    if (u == 1.0f) {
        return controlPoints.back();
    }

    const auto upper = std::upper_bound(knots.begin(), knots.end(), u);
    const int span = static_cast<int>(upper - knots.begin()) - 1;

    for (int i = span - degree; i <= span; i ++) {
        float weight = recursion(i, degree, u, knots);
        resultPosition.x += weight * controlPoints[i].x;
        resultPosition.y += weight * controlPoints[i].y;
    }
    return resultPosition;
}

// uses Cox-de Boor recursion formula to blend knots and control points
float recursion(int i, int degree, float u, const std::vector<float>& knots) { 
    // no recusion is needed for any points outside it's span
    if (u < knots[i] || u >= knots[i + degree + 1]) {
        return 0.0f;
    }

    // return the final float
    if (degree == 0) {
        if (u >= knots[i] && u < knots[i + 1]) {
            // in interval
            return 1.0f;
        } else {
            // not in interval
            return 0.0f;
        }
    }

    // first term of the blend
    float firstTerm = 0.0f;
    float firstDenominator = knots[i + degree] - knots[i];
    if (firstDenominator != 0.0f) {
        float factor = (u - knots[i]) / firstDenominator;
        firstTerm = factor * recursion(i, degree - 1, u, knots);
    }

    // second term of the blend
    float secondTerm = 0.0f;
    float secondDenominator = knots[i + degree + 1] - knots[i + 1];
    if (secondDenominator != 0.0f) {
        float factor = (knots[i + degree + 1] - u) / secondDenominator;
        secondTerm = factor * recursion(i + 1, degree - 1, u, knots);
    }

    return firstTerm + secondTerm;
}

// selects the precomputed derivative and evaluates the desired curve
Point evaluatePositionDerivatives(const PreparedSpline& spline, float u, int order) {
    const SplineCurve& curve = spline.curves[order];

    return evaluateSinglePoint(curve.controlPoints, curve.knots, u, curve.degree);
}

// constructucts the derivative curve
SplineCurve differentiateCurve(const SplineCurve& curve) {
    const auto& currentPoints = curve.controlPoints;
    const auto& currentKnots = curve.knots;
    const int degree = curve.degree;

    std::vector<Point> nextPoints;
    nextPoints.reserve(currentPoints.size() - 1);

    for (int i = 0; i + 1 < currentPoints.size(); i++) {
        float denominator = currentKnots[i + degree + 1] - currentKnots[i + 1];
        Point derivativePoint = {0.0f, 0.0f};

        if (denominator != 0.0f) {
            float scale = static_cast<float>(degree) / denominator;

            derivativePoint.x = scale * (currentPoints[i + 1].x - currentPoints[i].x);
            derivativePoint.y = scale * (currentPoints[i + 1].y - currentPoints[i].y);
        }

        nextPoints.push_back(derivativePoint);
    }

    // each derivative removes one knot from each end
    std::vector<float> nextKnots(currentKnots.begin() + 1, currentKnots.end() - 1);

    return {std::move(nextPoints), std::move(nextKnots), degree - 1};
}

// creates array of differientiated curves
PreparedSpline prepareSpline(const std::vector<Point>& controlPoints, const std::vector<float>& knots) {
    PreparedSpline result;
    result.curves[0] = SplineCurve{controlPoints, knots, 4};

    for (int order = 1; order <= 4; order++) {
        result.curves[order] = differentiateCurve(result.curves[order - 1]);
    }

    return result;
}

// creates array of evaluated curves
EvaluatedSpline evaluateSpline(const PreparedSpline& spline, float u, int maxOrder) {
    EvaluatedSpline result{};
    result.u = u;
    result.maxOrder = maxOrder;

    for (int order = 0; order <= maxOrder; order++) {
        result.values[order] = evaluatePositionDerivatives(spline, u, order);
    }

    return result;
}
