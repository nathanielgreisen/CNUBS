#include "pathing.h"
#include <cmath>

// Creates a point for each sampled u value (101 samples per spline by default).
std::vector<SplineSample> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& settings, int sampleCount) {
    std::vector<SplineSample> samples;
    const PreparedSpline spline = preparedSpline(controlPoints, knots);

    // Tangent and lock headings need to be unwrapped for TOPP-RA and TVLQR calculations.
    bool needsUnwrap = std::holds_alternative<TangentHeadingSetting>(settings) || std::holds_alternative<LockHeadingSetting>(settings);

    for (int i = 0; i < sampleCount; i++) {
        float u = static_cast<float>(i) / (sampleCount - 1);

        Point position = evaluatePositionDerivatives(spline, u, 0);
        float heading = calculateHeading(spline, settings, u, position);

        // unwrap heading based on the previous sample
        if (needsUnwrap && !samples.empty()) {
            float previous = samples.back().heading;
            heading = previous + std::remainder(heading - previous, 2.0f * pi);
        }

        samples.push_back(SplineSample{u, position, heading});
    }

    return samples;
}
