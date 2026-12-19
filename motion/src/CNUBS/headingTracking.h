#pragma once
#include "heading.h"
#include "headingTransition.h"
#include <variant>
#include <vector>

using TrackingHeadingSetting = std::variant<
    TangentHeadingSetting,
    LockHeadingSetting
>;

EvaluatedHeading evaluateRawTrackingHeading(const PreparedSpline& spline, float u, const TrackingHeadingSetting& setting);

class PreparedTrackingHeading {
    public:
        PreparedTrackingHeading(const PreparedSpline& spline, float startU, float endU, const TrackingHeadingSetting& settings, double referenceAngle);

        EvaluatedHeading evaluate(const PreparedSpline& spline, float u) const;

    private:
        struct AngleInterval {
            float endU;
            double startAngle;
        };

        TrackingHeadingSetting settings;
        std::vector<AngleInterval> intervals;
};
