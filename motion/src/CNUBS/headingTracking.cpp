#include "headingTracking.h"

// finds which way the robot should be facing at one u value 
EvaluatedHeading evaluateRawTrackingHeading(const PreparedSpline& spline, float u, const TrackingHeadingSetting& setting) {
    const bool followsTangent = std::holds_alternative<TangentHeadingSetting>(setting);
    const int maxDerivativeOrder = followsTangent ? 3 : 2;
    const EvaluatedSpline sample = evaluateSpline(spline, u, maxDerivativeOrder);
    const HeadingSettings existingSettings = std::visit(
        [](const auto& mode) -> HeadingSettings { return mode; },
        setting
    );
    const float angle = calculateHeading(sample, existingSettings);
    const HeadingDerivatives derivatives = evaluateHeadingDerivatives(sample, existingSettings);

    // returns calcuated heading and its derivatives
    return {angle, derivatives.first, derivatives.second};
}
