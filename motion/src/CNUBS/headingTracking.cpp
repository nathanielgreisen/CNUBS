#include "headingTracking.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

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

    // returns calculated heading and its derivatives
    return {angle, derivatives.first, derivatives.second};
}

// unwraps angles to be between 0 and > 360 degrees
static double unwrapNear(double angle, double referenceAngle) {
    constexpr double fullTurn = 2.0 * pi;
    return referenceAngle + std::remainder(angle - referenceAngle, fullTurn);
}

// prepares one tangent or lock range to keep heading continuous across angle wraps
PreparedTrackingHeading::PreparedTrackingHeading(const PreparedSpline& spline, float startU, float endU, const TrackingHeadingSetting& settings, double referenceAngle) : settings(settings) {
    const auto* lock = std::get_if<LockHeadingSetting>(&settings);
    const int directionOrder = lock ? 0 : 1;
    const auto& rateCurve = spline.curve(directionOrder + 1);

    // bound how quickly the tracking direction vector can change
    double maxRate = 0.0;
    for (const Point& point : rateCurve.controlPoints) {
        const double rate = std::hypot(double(point.x), double(point.y));
        maxRate = std::max(maxRate, rate);
    }

    double startAngle = unwrapNear(evaluateRawTrackingHeading(spline, startU, settings).angle, referenceAngle);
    std::vector<std::pair<float, float>> pending{{startU, endU}};
    constexpr int subdivisionBudget = 16384;
    int remaining = subdivisionBudget;

    // splits the range into intervals to determine which direction the robot should face as it wraps around
    while (!pending.empty()) {
        const auto [left, right] = pending.back();
        pending.pop_back();

        const auto sample = evaluateSpline(spline, left, directionOrder);
        const Point value = sample.values[directionOrder];
        const double x = lock ? double(lock->target.x) - value.x : value.x;
        const double y = lock ? double(lock->target.y) - value.y : value.y;
        const double length = std::hypot(x, y);
        const double maxChange = maxRate * (double(right) - left);
    
        // checks if interval is small enough to use one reference angle
        if (length > 0.0 && maxChange <= 0.5 * length) {
            intervals.push_back({right, startAngle});
            const double rawEnd = evaluateRawTrackingHeading(spline, right, settings).angle;
            startAngle =unwrapNear(rawEnd, startAngle);
            continue;
        }

        // splits interval into smaller pieces
        const float middle = (left + right) * 0.5f;
        if (middle == left || middle == right || remaining == 0) {
            // TODO: Give this failure a dedicated error type.
            throw std::domain_error("Cannot resolve continuous tracking heading.");
        }
        --remaining;

        // updates the interval endpoints
        pending.emplace_back(middle, right);
        pending.emplace_back(left, middle);
    }
}

// finds the robot's facing angle and its derivatives at one u value inside the prepared range
EvaluatedHeading PreparedTrackingHeading::evaluate(const PreparedSpline& spline, float u) const {
    auto interval = std::upper_bound(
        intervals.begin(), intervals.end(), u,
        [](float value, const AngleInterval& candidate) {
            return value < candidate.endU;
        }
    );

    if (interval == intervals.end()) {
        --interval;
    }

    EvaluatedHeading result = evaluateRawTrackingHeading(spline, u, settings);
    result.angle = unwrapNear(result.angle, interval->startAngle);
    return result;
}
