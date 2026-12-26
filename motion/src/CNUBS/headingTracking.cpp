#include "headingTracking.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

// helper for finding tracking heading derivative order
static int trackingDerivativeOrder(const TrackingHeadingSetting& settings) {
    return std::holds_alternative<TangentHeadingSetting>(settings) ? 3 : 2;
}

// calculate heading from an existing spline sample
static EvaluatedHeading evaluateRawTrackingHeading(const EvaluatedSpline& sample, const TrackingHeadingSetting& setting) {
    if (const auto* tangent = std::get_if<TangentHeadingSetting>(&setting)) {
        return evaluateTangentHeading(sample, *tangent);
    }

    return evaluateLockHeading(sample, std::get<LockHeadingSetting>(setting));
}

// finds which way the robot should be facing at one u value
float evaluateRawTrackingAngle(const PreparedSpline& spline, float u, const TrackingHeadingSetting& setting) {
    if (const auto* tangent = std::get_if<TangentHeadingSetting>(&setting)) {
        const auto sample = evaluateSpline(spline, u, 1);
        const Point& direction = sample.values[1];
        return tangentHeading(*tangent, direction.x, direction.y);
    }

    const auto sample = evaluateSpline(spline, u, 0);
    return lockHeading(std::get<LockHeadingSetting>(setting), sample.values[0]);
}

// chooses the equivalent angle closest to the reference angle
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

    double startAngle = unwrapNear(evaluateRawTrackingAngle(spline, startU, settings), referenceAngle);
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
            const double rawEnd = evaluateRawTrackingAngle(spline, right, settings);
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

int PreparedTrackingHeading::maxDerivativeOrder() const {
    return trackingDerivativeOrder(settings);
}

// finds the robot's facing angle and its derivatives at a given sample
EvaluatedHeading PreparedTrackingHeading::evaluate(const EvaluatedSpline& sample) const {
    const float u = sample.u;
    auto interval = std::upper_bound(
        intervals.begin(), intervals.end(), u,
        [](float value, const AngleInterval& candidate) {
            return value < candidate.endU;
        }
    );

    if (interval == intervals.end()) {
        --interval;
    }

    EvaluatedHeading result = evaluateRawTrackingHeading(sample, settings);
    result.angle = unwrapNear(result.angle, interval->startAngle);
    return result;
}

// evaluates the spline at the specific u value
EvaluatedHeading PreparedTrackingHeading::evaluate(const PreparedSpline& spline, float u) const {
    const auto sample = evaluateSpline(spline, u, maxDerivativeOrder());
    return evaluate(sample);
}
