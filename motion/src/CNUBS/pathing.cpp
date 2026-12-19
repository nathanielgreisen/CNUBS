#include "pathing.h"
#include <variant>

// evaluates the spline and heading at u for a single heading mode
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, float u, const HeadingSettings& settings) {
    const int maxOrder = std::holds_alternative<TangentHeadingSetting>(settings) ? 3 : 2;
    const EvaluatedSpline sample = evaluateSpline(spline, u, maxOrder);
    const float heading = calculateHeading(sample, settings);

    return EvaluatedPathing{
        sample.values[0], 
        sample.values[1], 
        sample.values[2], 
        heading, 
        evaluateHeadingDerivatives(sample, settings)
    };
}

// evaluates the spline and heading at u for a heading profile with multiple ranges
EvaluatedPathing evaluatePathing(const PreparedSpline& spline, double u, const PreparedHeadingProfile& profile) {
    const EvaluatedSpline sample = evaluateSpline(spline, static_cast<float>(u), 2);
    const EvaluatedHeading heading = profile.evaluate(spline, u);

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
