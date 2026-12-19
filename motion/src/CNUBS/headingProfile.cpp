#include "headingProfile.h"
#include <algorithm>
#include <utility>
#include <iterator>

PreparedHeadingProfile::PreparedHeadingProfile(std::vector<PreparedHeadingRange> ranges) : ranges(std::move(ranges)) {}

// finds the active range and returns the heading and derivatives at u
EvaluatedHeading PreparedHeadingProfile::evaluate(double u) const {
    // finds the interval the specific u value applies to
    auto range = std::upper_bound(ranges.begin(), ranges.end(), u, [](double value, const PreparedHeadingRange& candidate) {
        return value < candidate.endU;
    });

    // when u = 1, use the last range
    if (range == ranges.end()) {
        --range;
    }
    const auto& mode = range->mode;

    // constant heading
    if (const auto* constant = std::get_if<ConstantHeadingSetting>(&mode)) {
        return {constant->angle, 0.0, 0.0};
    }

    // linear heading
    if (const auto* linear = std::get_if<LinearHeadingSetting>(&mode)) {
        const double startU = range == ranges.begin() ? 0.0 : std::prev(range)->endU;
        const double width = range->endU - startU;
        const double localU = (u - startU) / width;
        const double angleChange = static_cast<double>(linear->finalAngle) - linear->initialAngle;

        return {
            linearHeading(*linear, static_cast<float>(localU)),
            angleChange / width,
            0.0
        };
    }

    // returns the final calculated heading and derivatives at specific u value 
    return std::get<PreparedHeadingTransition>(mode).evaluate(u);
}
