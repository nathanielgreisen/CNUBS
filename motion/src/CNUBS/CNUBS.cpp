#include "CNUBS.h"
#include <vector>

std::vector<Point> splinePoints; // complete vector of x,y positions

//? This will eventually be calcuated in another file
//? currently we are only testing with one spline
std::vector<Point> controlPoints = {
    {0.0, 0.0},
    {1.0, 2.0},
    {2.0, 3.0},
    {4.0, 1.0},
    {5.0, 0.0}
};
int knots[10] = {0,0,0,0,0,1,1,1,1,1};

int main() {
    
    
    // adds new point for every u values (101 per spline)
    for (int i = 0; i <= 100; i ++) {
        float u = i / 100.0f;
        splinePoints.push_back(evaluateSinglePoint(u));
    }

    return 0;
}

// evalualutes one x,y value for specific u value
Point evaluateSinglePoint(float u) {
    Point resultPosition{0.0f, 0.0f};

    // return endpoint
    if (u == 1.0f) {
        return controlPoints.back();
    }

    for (int i = 0; i < std::size(controlPoints); i ++) {
        float weight = recursion(i, 4, u);
        resultPosition.x += weight * controlPoints[i].x;
        resultPosition.y += weight * controlPoints[i].y;
    }
    return resultPosition;
}

// uses Cox-de Boor recursion formula to blend knots and control points
float recursion(int i, int degree, float u) { 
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
        firstTerm = factor * recursion(i, degree - 1, u);
    }

    // second term of the blend
    float secondTerm = 0.0f;
    float secondDenominator = knots[i + degree + 1] - knots[i + 1];
    if (secondDenominator != 0.0f) {
        float factor = (knots[i + degree + 1] - u) / secondDenominator;
        secondTerm = factor * recursion(i + 1, degree - 1, u);
    }

    return firstTerm + secondTerm;
}