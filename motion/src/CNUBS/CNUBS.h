#pragma once
#include <vector>
#include <array>

struct Point {
    // Positions and displacement vectors use millimeters
    float x; // in millimeters
    float y; // in millimeters
};

struct SplineCurve {
    std::vector<Point> controlPoints;
    std::vector<float> knots;
    int degree;
};

struct PreparedSpline {
    std::array<SplineCurve, 5> curves;
};

Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree = 4);
float recursion(int i, int degree, float u, const std::vector<float>& knots);
Point evaluatePositionDerivatives(const PreparedSpline& spline, float u, int order);
SplineCurve differentiateCurve(const SplineCurve& curve);
PreparedSpline preparedSpline(const std::vector<Point>& controlPoint, const std::vector<float>& knots);

