#pragma once
#include "heading.h"
#include "headingTracking.h"
#include <variant>
#include <vector>
#include <array>

struct SmoothHeadingHandoff {};

using HeadingRangeMode = std::variant<
    ConstantHeadingSetting,
    LinearHeadingSetting,
    TangentHeadingSetting,
    LockHeadingSetting,
    SmoothHeadingHandoff
>;

struct HeadingRangeSetting {
    double endU;
    HeadingRangeMode mode;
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

        EvaluatedHeading evaluate(const PreparedSpline& spline, double u, EvaluatedSpline& pathSample) const;

        const std::vector<PreparedHeadingRange>& getRanges() const { return ranges; }

    private:
        std::vector<PreparedHeadingRange> ranges;
};

PreparedHeadingProfile prepareHeadingProfile(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& settings);
