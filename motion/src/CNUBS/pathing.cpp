#include "pathing.h"
#include <cmath>

// creates  new point for every u values (101 per spline)
// This is called twice, once for visualizer and once for sending to TOPPRA
std::vector<SplineSample> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& settings, int sampleCount) {
    std::vector<SplineSample> samples;

    // tangent and lock headings need to be unwrapped for TOPP-RA and TVLQR calcuations 
    bool needsUnwrap = std::holds_alternative<TangantHeadingSetting>(settings) || std::holds_alternative<LockHeadingSetting>(settings);

    for (int i = 0; i < sampleCount; i++) {
        float u = static_cast<float>(i) / (sampleCount - 1);

        Point position = evaluateSinglePoint(controlPoints, knots, u);
        float heading = calculateHeading(controlPoints, knots, settings, u, position);

        // unwrap before solving this sample
        if (needsUnwrap && !samples.empty()) {
            float previous = samples.back().heading;
            heading = previous + std::remainder(heading - previous, 360.0f);
        }

        samples.push_back(SplineSample{u, position, heading});
    }

    return samples;
}