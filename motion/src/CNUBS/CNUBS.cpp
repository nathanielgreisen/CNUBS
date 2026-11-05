#include "CNUBS.h"
#include <vector>

struct Point {
    float x;
    float y;
};

std::vector<Point> controlPoints = {
    {0.0, 0.0},
    {1.0, 2.0},
    {2.0, 3.0},
    {4.0, 1.0},
    {5.0, 0.0}
};

int knots[10] = {0,0,0,0,0,1,1,1,1,1};

float u = 0;

int main() {
    // I'm guessing there will be a while loop here to run the c(u) function for every u value (quantified)
    // this will return a vector of x and y values per u value?

    recursion(0, 4, u);

    
    return 0;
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