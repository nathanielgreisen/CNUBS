#pragma once 
#include "pathConstraints.h"
#include <optional>
#include <vector>

// parameter speeds are per second, calculated durations are in milliseconds
struct ParameterState {
    double u;
    double speed;         // du/dt, per second
    double acceleration;  // d²u/dt², per second squared
    double jerk = 0.0;    // d³u/dt³, per second cubed
};

// restricts editing timing data (time units in milliseconds)
class ParameterTimeLaw {
    public:
        static std::optional<ParameterTimeLaw> create(const std::vector<PathConstraintSample>& samples, std::vector<double> squaredSpeeds);
        std::optional<ParameterState> evaluate(double timeMs) const;
        double duration() const;
        // Rest-to-rest smoothing with a single moving average (box kernel) over the
        // window, in milliseconds. Acceleration becomes trapezoidal (constant-jerk ramps),
        // and a window of one wobble period cancels that wobble. Geometry is unchanged.
        std::optional<ParameterTimeLaw> smoothed(double windowMs) const;
        std::optional<ParameterTimeLaw> stretchedTo(double durationMs) const;
        std::vector<double> criticalTimes() const;
    private:
        ParameterTimeLaw() = default;
        std::vector<double> parameters;
        std::vector<double> squaredSpeeds;
        std::vector<double> timestamps;
        std::vector<double> segmentSpeeds;
        std::vector<double> segmentAccelerations;
        double smoothingWindowMs = 0.0;
        double timeScale = 1.0;
        double targetDurationMs = 0.0;
        std::optional<ParameterState> evaluateOriginal(double timeMs) const;
        ParameterState evaluateSmoothed(double timeMs) const;
};
