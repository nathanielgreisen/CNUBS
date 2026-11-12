#include "timeParameterization.h"
#include <cmath>

// returns a vector of the arrival timestamp at each sample (101 samples gives 101 timestamps)
std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult) {
    if (samples.size() < 2 || forwardResult.squaredSpeeds.size() != samples.size()) {
        return std::nullopt;
    }

    // check squared speed validity
    for (double squaredSpeed : forwardResult.squaredSpeeds) {
        if (!std::isfinite(squaredSpeed) || squaredSpeed < 0.0) {
            return std::nullopt;
        }
    }

    // begin trajectory at time 0
    std::vector<double> timestamps(samples.size(), 0.0);
    
    for(int currentIndex = 0; currentIndex + 1 < samples.size(); currentIndex++) {
        const int nextIndex = currentIndex + 1;
        const double deltaU = static_cast<double>(samples[nextIndex].u) - static_cast<double>(samples[currentIndex].u);

        if (!std::isfinite(deltaU) || deltaU <= 0.0) {
            return std::nullopt;
        }

        // convert squared speeds back to parameter speeds
        const double currentSpeed = std::sqrt(forwardResult.squaredSpeeds[currentIndex]);
        const double nextSpeed = std::sqrt(forwardResult.squaredSpeeds[nextIndex]);
        const double speedSum = currentSpeed + nextSpeed;

        // check converted speed validity
        if (!std::isfinite(speedSum) || speedSum <= 0.0) {
            return std::nullopt;
        }

        // time calculation
        const double duration = 2.0 * deltaU / speedSum;
        const double nextTime = timestamps[currentIndex] + duration;

        if (!std::isfinite(nextTime) || nextTime <= timestamps[currentIndex]) {
            return std::nullopt;
        }

        timestamps[nextIndex] = nextTime;
    }

    return timestamps;
}
