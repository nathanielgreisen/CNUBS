#pragma once
#include <vector>
#include <array>

inline constexpr int cnubsDegree = 4;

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
    std::array<SplineCurve, cnubsDegree + 1> curves;
};

struct EvaluatedSpline {
    float u;
    std::array<Point, cnubsDegree + 1> values{};
    int maxOrder;
};

Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree = cnubsDegree);
PreparedSpline prepareSpline(const std::vector<Point>& controlPoint, const std::vector<float>& knots);
EvaluatedSpline evaluateSpline(const PreparedSpline& spline, float u, int maxOrder);