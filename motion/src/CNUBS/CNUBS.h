#pragma once
#include <vector>

struct Point {
    float x;
    float y;
};

Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree = 4);
Point elaluateDerivative(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u);
float recursion(int i, int degree, float u, const std::vector<float>& knots);
