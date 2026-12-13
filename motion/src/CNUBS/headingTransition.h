#pragma once
#include <array>

struct EvaluatedHeading {
    double angle;  // radians
    double first;  // radians per global u
    double second; // radian per global u squared
};

class PreparedHeadingTransition {
    public:
        PreparedHeadingTransition(double startU, double endU, const EvaluatedHeading& start, const EvaluatedHeading& end);
        EvaluatedHeading evaluate(double u) const;

    private:
        double startU;
        double inverseWidth;
        std::array<double, 6> coefficients;
};
