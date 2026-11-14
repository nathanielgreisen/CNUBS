#pragma once 
#include "passes.h"
#include <optional>
#include <vector>

// parameter speeds are in seconds, calcuated durations are in milliseconds
struct ParameterState {
    double u;
    double speed;         // du/dt, per second
    double acceleration;  // d²u/dt², per second squared
};

// restricts editing timing data (time units in milliseconds)
class ParameterTimeLaw {
    public:
        static std::optional<ParameterTimeLaw> create(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
        std::optional<ParameterState> evaluate(double timeMs) const;
        double duration() const;
    private:
        ParameterTimeLaw() = default;
        std::vector<double> parameters;
        std::vector<double> squaredSpeeds;
        std::vector<double> timestamps;
};

std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
