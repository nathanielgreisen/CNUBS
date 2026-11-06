#include "CNUBS.h"
#include <vector>

// creates  new point for every u values (101 per spline)
std::vector<Point> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots) {  
    std::vector<Point> splinePoints; // vector of all x,y coordinates

    for (int i = 0; i <= 100; i ++) {
        float u = i / 100.0f;
        splinePoints.push_back(evaluateSinglePoint(controlPoints, knots, u));
    }
    return splinePoints;
}

// evalualutes one x,y value for specific u value
Point evaluateSinglePoint(const std::vector<Point>& controlPoints, const std::vector<float>& knots, float u) {
    Point resultPosition{0.0f, 0.0f};

    // return endpoint
    if (u == 1.0f) {
        return controlPoints.back();
    }

    for (int i = 0; i < std::size(controlPoints); i ++) {
        float weight = recursion(i, 4, u, knots);
        resultPosition.x += weight * controlPoints[i].x;
        resultPosition.y += weight * controlPoints[i].y;
    }
    return resultPosition;
}

// uses Cox-de Boor recursion formula to blend knots and control points
float recursion(int i, int degree, float u, const std::vector<float>& knots) { 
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