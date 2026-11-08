#pragma once
#include <vector>

struct Point {
    float x;
    float y;
};

std::vector<Point> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots);
Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u, int degree = 4);
Point elaluateDerivative(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u);
float recursion(int i, int degrees, float u, const std::vector<float>& knots);