#include "headingProfile.h"
#include <algorithm>
#include <utility>
#include <iterator>
#include <stdexcept>

PreparedHeadingProfile::PreparedHeadingProfile(std::vector<PreparedHeadingRange> ranges) : ranges(std::move(ranges)) {}

// calculates the heading and derivatives at u for a specified range 
static EvaluatedHeading evaluateRange(const PreparedSpline& spline, const PreparedHeadingRange& range, double startU, double u) {
    const auto& mode = range.mode;

    // constant heading
    if (const auto* constant = std::get_if<ConstantHeadingSetting>(&mode)) {
        return {constant->angle, 0.0, 0.0};
    }

    // linear heading
    if (const auto* linear = std::get_if<LinearHeadingSetting>(&mode)) {
        const double width = range.endU - startU;
        const double localU = (u - startU) / width;
        const double angleChange = static_cast<double>(linear->finalAngle) - linear->initialAngle;

        return {
            linearHeading(*linear, static_cast<float>(localU)),
            angleChange / width,
            0.0
        };
    }

    // tracking heading (tangent or lock)
    if (const auto* tracking = std::get_if<PreparedTrackingHeading>(&mode)) {
        return tracking->evaluate(spline, static_cast<float>(u));
    }

    // returns smooth transition at global u (heading and first two derivatives)
    return std::get<PreparedHeadingTransition>(mode).evaluate(u);
}

// finds the active range and returns the heading and derivatives at u
EvaluatedHeading PreparedHeadingProfile::evaluate(const PreparedSpline& spline, double u) const {
    // finds the interval the specific u value applies to
    auto range = std::upper_bound(ranges.begin(), ranges.end(), u, [](double value, const PreparedHeadingRange& candidate) {
        return value < candidate.endU;
    });

    // deterimines where the range begins
    if (range == ranges.end()) {
        --range;
    }
    const double startU = range == ranges.begin() ? 0.0 : std::prev(range)->endU;

    return evaluateRange(spline, *range, startU, u);
}

// prepares each range and builds smooth transitions between ranges 
PreparedHeadingProfile prepareHeadingProfile(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& settings) {
    // ensures at least one range exists
    if (settings.empty()) {
        // TODO: create actual error type
        throw std::invalid_argument("Heading profile needs at least one range.");
    }

    std::vector<PreparedHeadingRange> prepared;
    prepared.reserve(settings.size());
    const auto prepareRange = [&](const HeadingRangeSetting& range, double startU, double referenceAngle) -> PreparedHeadingRange {
        // constant heading
        if (const auto* constant = std::get_if<ConstantHeadingSetting>(&range.mode)) {
            return {range.endU, *constant};
        }

        // linear heading
        if (const auto* linear = std::get_if<LinearHeadingSetting>(&range.mode)) {
            return {range.endU, *linear};
        }

        // tracking heading (tangent or lock)
        const auto& tracking = std::get<TrackingHeadingSetting>(range.mode);
        const auto start = static_cast<float>(startU);
        const auto end = static_cast<float>(range.endU);

        if (prepared.empty()) {
            referenceAngle = evaluateRawTrackingHeading(spline, start, tracking).angle;
        }

        return {
            range.endU,
            PreparedTrackingHeading(spline, start, end, tracking, referenceAngle)
        };
    };

    double startU = 0.0;
    EvaluatedHeading previousEnd{};

    // builds the prepared profile as it transitions between heading types
    for (std::size_t i = 0; i < settings.size(); i++) {
        const auto& range = settings[i];

        // prepares ranges with heading types (has its own heading rules) 
        if (!std::holds_alternative<SmoothHeadingHandoff>(range.mode)) {
            prepared.push_back(prepareRange(range, startU, previousEnd.angle));
        } else { // creates smooth transition handoffs between ranges
            // ensures there is a heading type on both sides
            if (prepared.empty() || i + 1 == settings.size() ||
                std::holds_alternative<SmoothHeadingHandoff>(settings[i + 1].mode)) {
                // TODO: create actual error type
                throw std::invalid_argument("A smooth heading handoff needs a regular range on each side.");
            }

            const double handoffEndU = range.endU;
            auto next = prepareRange(settings[i + 1], handoffEndU, previousEnd.angle);
            const auto nextStart = evaluateRange(spline, next, handoffEndU, handoffEndU);

            // adds the smooth turn and next range to the prepared profile`
            prepared.push_back({
                handoffEndU,
                PreparedHeadingTransition(startU, handoffEndU, previousEnd, nextStart)
            });
            prepared.push_back(std::move(next));

            // skip the next range (it was already accounted for)
            i++;
            startU = handoffEndU;
        }

        const auto& last = prepared.back();
        previousEnd = evaluateRange(spline, last, startU, last.endU);
        startU = last.endU;
    }

    // return the final heading profile with all ranges and transitions prepared
    return PreparedHeadingProfile(std::move(prepared));
}
