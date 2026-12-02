#include "pathing.h"
#include <variant>

EvaluatedPathing evaluatePathing(const PreparedSpline& spline, float u, const HeadingSettings& settings) {
    const int maxOrder = std::holds_alternative<TangentHeadingSetting>(settings) ? 4 : 3;
    const EvaluatedSpline sample = evaluateSpline(spline, u, maxOrder);
    const float heading = calculateHeading(sample, settings);

    return EvaluatedPathing{sample.values[0], sample.values[1], sample.values[2], heading, evaluateHeadingDerivatives(sample, settings), sample.values[3]};
}
