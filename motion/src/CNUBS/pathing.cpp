#include "pathing.h"
#include <variant>

// evaluates the spline and heading at u for a heading profile with multiple ranges
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, double u, const PreparedHeadingProfile& profile) {
    EvaluatedSpline sample{};
    const EvaluatedHeading heading = profile.evaluate(spline, u, sample);

    return EvaluatedPathing{
        sample.values[0],
        sample.values[1],
        sample.values[2],
        static_cast<float>(heading.angle),
        { 
            static_cast<float>(heading.first),
            static_cast<float>(heading.second)
        }
    };
}
