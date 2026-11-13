#pragma once 
#include "passes.h"
#include <optional>
#include <vector>

struct ParameterState {
    double u;
    double speed;
    double acceleration;
};

// restricts editing timing data
class ParameterTimeLaw {
    public:
        static std::optional<ParameterTimeLaw> create(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
        std::optional<ParameterState> evaluate(double time) const;
        double duration() const;
    private:
        ParameterTimeLaw() = default;
        std::vector<double> parameters;
        std::vector<double> squaredSpeeds;
        std::vector<double> timestamps;
};

std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult);
