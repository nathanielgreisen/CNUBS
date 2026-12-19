#include "headingTransition.h"

// initializes constructor for calculating the heading and derivatives at both ends of the interval
PreparedHeadingTransition::PreparedHeadingTransition(double startU, double endU, const EvaluatedHeading& start, const EvaluatedHeading& end) :
    startU(startU), inverseWidth(1.0 / (endU - startU)) {
    const double width = endU - startU;
    
    // coefficients for defining the heading curve of the spline
    auto& c = coefficients;

    c[0] = start.angle;                        // sets starting angle
    c[1] = start.first * width;                // sets starting first derivative
    c[2] = 0.5 * start.second * width * width; // sets starting second derivative

    // calculates the difference from the desired ending heading to the starting heading position
    const double remainingAngle = end.angle - (c[0] + c[1] + c[2]);
    const double remainingFirst = end.first * width - (c[1] + 2.0 * c[2]);
    const double remainingSecond = end.second * width * width - 2.0 * c[2];

    // calculates the coefficient orders for shaping the heading curve
    c[3] = 10.0 * remainingAngle - 4.0 * remainingFirst + 0.5 * remainingSecond;
    c[4] = -15.0 * remainingAngle + 7.0 * remainingFirst - remainingSecond;
    c[5] = 6.0 * remainingAngle - 3.0 * remainingFirst + 0.5 * remainingSecond;
}

// uses the PreparedHeadingTransition constructor to find the heading and derivatives for one u value on the spline
EvaluatedHeading PreparedHeadingTransition::evaluate(double u) const {
    const double t = (u - startU) * inverseWidth;
    const auto& c = coefficients;

    // calculates the heading, slope, and second derivative at progress t
    const double angle = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    const double firstLocal = c[1] + t * (2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5])));
    const double secondLocal = 2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]));

    // returns the evaluated heading at the desired u value
    return {
        angle,
        firstLocal * inverseWidth,
        secondLocal * inverseWidth * inverseWidth
    };
}
