#include "headingProfile.h"
#include <algorithm>
#include <utility>
#include <iterator>
#include <stdexcept>

PreparedHeadingProfile::PreparedHeadingProfile(std::vector<PreparedHeadingRange> ranges) : ranges(std::move(ranges)) {}

// calculates the heading and derivatives at u for a specified range 
static EvaluatedHeading evaluateRange(const PreparedSpline& spline, const PreparedHeadingRange& range, double startU, double u, const EvaluatedSpline* pathSample = nullptr) {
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
        if (pathSample != nullptr) {
            return tracking->evaluate(*pathSample);
        }

        return tracking->evaluate(spline, static_cast<float>(u));
    }

    // returns smooth transition at global u (heading and first two derivatives)
    return std::get<PreparedHeadingTransition>(mode).evaluate(u);
}

// fills pathSample and returns the heading and its derivatives at u
EvaluatedHeading PreparedHeadingProfile::evaluate(const PreparedSpline& spline, double u, EvaluatedSpline& pathSample) const {
    // finds the interval the specific u value applies to
    auto range = std::upper_bound(ranges.begin(), ranges.end(), u, [](double value, const PreparedHeadingRange& candidate) {
        return value < candidate.endU;
    });

    // determines where the range begins
    if (range == ranges.end()) {
        --range;
    }
    const double startU = range == ranges.begin() ? 0.0 : std::prev(range)->endU;

    const auto* tracking = std::get_if<PreparedTrackingHeading>(&range->mode);
    const int maxOrder = tracking ? tracking->maxDerivativeOrder() : 2;
    pathSample = evaluateSpline(spline, static_cast<float>(u), maxOrder);

    return evaluateRange(spline, *range, startU, u, &pathSample);
}

// prepares each range and builds smooth transitions between ranges 
PreparedHeadingProfile prepareHeadingProfile(const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& settings) {
    // ensures at least one range exists
    if (settings.empty()) {
        // TODO: create actual error type
        throw std::invalid_argument("A heading profile needs at least one range.");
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
        const auto* tangent = std::get_if<TangentHeadingSetting>(&range.mode);
        const TrackingHeadingSetting tracking = tangent ? TrackingHeadingSetting{*tangent} : TrackingHeadingSetting{std::get<LockHeadingSetting>(range.mode)};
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

            // adds the smooth turn and next range to the prepared profile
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

// initializes constructor for calculating the heading and derivatives at both ends of the interval
PreparedHeadingTransition::PreparedHeadingTransition(double startU, double endU, const EvaluatedHeading& start, const EvaluatedHeading& end) :
    startU(startU), inverseWidth(1.0 / (endU - startU)) {
    const double width = endU - startU;

    // coefficients for defining the heading curve of the spline
    auto& c = coefficients;

    c[0] = start.angle;                        // sets starting angle
    c[1] = start.first * width;                // sets starting first derivative
    c[2] = 0.5 * start.second * width * width; // sets starting second derivative

    // calculates the difference from the desired ending heading to the starting heading position
    const double remainingAngle = end.angle - (c[0] + c[1] + c[2]);
    const double remainingFirst = end.first * width - (c[1] + 2.0 * c[2]);
    const double remainingSecond = end.second * width * width - 2.0 * c[2];

    // calculates the coefficient orders for shaping the heading curve
    c[3] = 10.0 * remainingAngle - 4.0 * remainingFirst + 0.5 * remainingSecond;
    c[4] = -15.0 * remainingAngle + 7.0 * remainingFirst - remainingSecond;
    c[5] = 6.0 * remainingAngle - 3.0 * remainingFirst + 0.5 * remainingSecond;
}

// uses the PreparedHeadingTransition constructor to find the heading and derivatives for one u value on the spline
EvaluatedHeading PreparedHeadingTransition::evaluate(double u) const {
    const double t = (u - startU) * inverseWidth;
    const auto& c = coefficients;

    // calculates the heading, slope, and second derivative at progress t
    const double angle = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    const double firstLocal = c[1] + t * (2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5])));
    const double secondLocal = 2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]));

    // returns the evaluated heading at the desired u value
    return {
        angle,
        firstLocal * inverseWidth,
        secondLocal * inverseWidth * inverseWidth
    };
}
