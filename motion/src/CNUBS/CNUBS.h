#pragma once
#include <vector>

struct Point {
    // Positions and displacement vectors use millimeters
    float x; // in millimeters
    float y; // in millimeters
};

Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree = 4);
Point evaluatePositionDerivatives(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int order);
float recursion(int i, int degree, float u, const std::vector<float>& knots);
