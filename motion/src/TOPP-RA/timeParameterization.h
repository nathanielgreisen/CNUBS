#pragma once 
#include "pathConstraints.h"
#include <optional>
#include <vector>

// parameter speeds are per second, calculated durations are in milliseconds
struct ParameterState {
    double u;
    double speed;         // du/dt, per second
    double acceleration;  // d²u/dt², per second squared
};

// restricts editing timing data (time units in milliseconds)
class ParameterTimeLaw {
    public:
        static std::optional<ParameterTimeLaw> create(const std::vector<PathConstraintSample>& samples, std::vector<double> squaredSpeeds);
        std::optional<ParameterState> evaluate(double timeMs) const;
        std::optional<double> timeAtU(double u) const;
        double duration() const;
        void slowDown(double factor);
        const std::vector<double>& breakPoints() const {return timestamps;}
    private:
        ParameterTimeLaw() = default;
        std::vector<double> parameters;
        std::vector<double> squaredSpeeds;
        std::vector<double> timestamps;
};
