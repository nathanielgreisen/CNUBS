#pragma once
#include "heading.h"
#include "headingTransition.h"
#include "headingTracking.h"
#include <variant>
#include <vector>

using PreparedHeadingMode = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    PreparedHeadingTransition,
    PreparedTrackingHeading
>;
struct PreparedHeadingRange {
    double endU;
    PreparedHeadingMode mode;
};

class PreparedHeadingProfile {
    public:
        explicit PreparedHeadingProfile(std::vector<PreparedHeadingRange> ranges);

        EvaluatedHeading evaluate(const PreparedSpline& spline, double u) const;

    private:
        std::vector<PreparedHeadingRange> ranges;
};

struct SmoothHeadingHandoff {};

using HeadingRangeMode = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    TrackingHeadingSetting,
    SmoothHeadingHandoff
>;

struct HeadingRangeSetting {
    double endU;
    HeadingRangeMode mode;
};

PreparedHeadingProfile prepareHeadingProfile(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& settings);
