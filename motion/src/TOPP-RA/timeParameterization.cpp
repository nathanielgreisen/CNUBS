#include "timeParameterization.h"
#include <cmath>
#include <utility>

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
    
    for(std::size_t currentIndex = 0; currentIndex + 1 < samples.size(); currentIndex++) {
        const std::size_t nextIndex = currentIndex + 1;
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

// calcuates and packages timestamps from the passes speed profile 
std::optional<ParameterTimeLaw> ParameterTimeLaw::create(const std::vector<PathConstraintSample>& samples, const ForwardPassResult& forwardResult) {
    auto arrivalTimes = computeTimestamps(samples, forwardResult);
    
    // check validitity 
    if (!arrivalTimes) {
        return std::nullopt;
    }

    // creates time object and stores timestamps
    ParameterTimeLaw result;
    result.parameters.reserve(samples.size());

    for (const PathConstraintSample& sample : samples) {
        result.parameters.push_back(sample.u);
    }

    result.squaredSpeeds = forwardResult.squaredSpeeds;
    result.timestamps = std::move(*arrivalTimes);

    return result;
}

double ParameterTimeLaw::duration() const {
    return timestamps.back();
}

// finds u(t) -- gives parameter position, speed, and acceleration at a given time
std::optional<ParameterState> ParameterTimeLaw::evaluate(double time) const {
    const std::size_t sampleCount = parameters.size();

    // check time validity 
    if (!std::isfinite(time) || time < timestamps.front() || time > timestamps.back()) {
        return std::nullopt;
    }

    // find the segment containing the requested time
    std::size_t segmentIndex = 0;
    while (segmentIndex + 1 < sampleCount - 1 && time >= timestamps[segmentIndex + 1]) {
        segmentIndex++;
    }

    // finds motion values at found interval
    const double squaredSpeed = squaredSpeeds[segmentIndex];
    const double nextSquaredSpeed = squaredSpeeds[segmentIndex + 1];
    const double deltaU = parameters[segmentIndex + 1] - parameters[segmentIndex];
    const double acceleration = (nextSquaredSpeed - squaredSpeed) / (2.0 * deltaU);

    // check validity
    if (!std::isfinite(acceleration)) {
        return std::nullopt;
    }

    const double startingSpeed = std::sqrt(squaredSpeed);
    const double elapsedTime = time - timestamps[segmentIndex];

    // stores parameter position, speed, and acceleration within the segment
    ParameterState state{
        static_cast<double>(parameters[segmentIndex]) + startingSpeed * elapsedTime + 0.5 * acceleration * elapsedTime * elapsedTime, 
        startingSpeed + acceleration * elapsedTime,
        acceleration
    };

    // account for tolerances at the endpoint
    if (time == timestamps.back()) {
        const double endingSquaredSpeed = squaredSpeeds.back();

        state.u = parameters.back();
        state.speed = std::sqrt(endingSquaredSpeed);
    }

    // check validity
    if (!std::isfinite(state.u) || !std::isfinite(state.speed)) {
        return std::nullopt;
    }

    return state;
}
