#include "pathing.h"
#include <cmath>

// Creates a point for each sampled u value (101 samples per spline by default).
// This is called twice, once for the visualizer and once for sending to TOPP-RA.
std::vector<SplineSample> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& settings, int sampleCount) {
    std::vector<SplineSample> samples;

    // Tangent and lock headings need to be unwrapped for TOPP-RA and TVLQR calculations.
    bool needsUnwrap = std::holds_alternative<TangantHeadingSetting>(settings) || std::holds_alternative<LockHeadingSetting>(settings);

    for (int i = 0; i < sampleCount; i++) {
        float u = static_cast<float>(i) / (sampleCount - 1);

        Point position = evaluateSinglePoint(controlPoints, knots, u);
        float heading = calculateHeading(controlPoints, knots, settings, u, position);

        // unwrap before solving this sample
        if (needsUnwrap && !samples.empty()) {
            float previous = samples.back().heading;
            heading = previous + std::remainder(heading - previous, 2.0f * pi);
        }

        samples.push_back(SplineSample{u, position, heading});
    }

    return samples;
}
