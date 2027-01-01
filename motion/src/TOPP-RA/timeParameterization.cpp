#include "timeParameterization.h"
#include <cmath>
#include <utility>
#include <algorithm>

// returns one arrival timestamp per planning grid point
static std::optional<std::vector<double>> computeTimestamps(const std::vector<PathConstraintSample>& samples, const std::vector<double>& squaredSpeeds) {
    // begin trajectory at time 0
    std::vector<double> timestamps(samples.size(), 0.0);
    
    for(std::size_t currentIndex = 0; currentIndex + 1 < samples.size(); currentIndex++) {
        const std::size_t nextIndex = currentIndex + 1;
        const double deltaU = static_cast<double>(samples[nextIndex].u) - static_cast<double>(samples[currentIndex].u);

        if (!std::isfinite(deltaU) || deltaU <= 0.0) {
            return std::nullopt;
        }

        // convert squared speeds back to parameter speeds
        const double currentSpeed = std::sqrt(squaredSpeeds[currentIndex]);
        const double nextSpeed = std::sqrt(squaredSpeeds[nextIndex]);
        const double speedSum = currentSpeed + nextSpeed;

        // check converted speed validity
        if (speedSum <= 0.0) {
            return std::nullopt;
        }

        // Parameter speeds are per second; calculated durations are milliseconds.
        const double durationMs = 2000.0 * deltaU / speedSum;
        const double nextTime = timestamps[currentIndex] + durationMs;

        if (!std::isfinite(nextTime) || nextTime <= timestamps[currentIndex]) {
            return std::nullopt;
        }

        timestamps[nextIndex] = nextTime;
    }

    return timestamps;
}

// calculates and packages timestamps from the passes' speed profile
std::optional<ParameterTimeLaw> ParameterTimeLaw::create(const std::vector<PathConstraintSample>& samples, std::vector<double> squaredSpeeds) {
    auto arrivalTimes = computeTimestamps(samples, squaredSpeeds);
    
    // check validity
    if (!arrivalTimes) {
        return std::nullopt;
    }

    // creates time object and stores timestamps
    ParameterTimeLaw result;
    result.parameters.reserve(samples.size());

    for (const PathConstraintSample& sample : samples) {
        result.parameters.push_back(sample.u);
    }

    result.squaredSpeeds = std::move(squaredSpeeds);
    result.timestamps = std::move(*arrivalTimes);

    return result;
}

double ParameterTimeLaw::duration() const {
    return timestamps.back();
}

void ParameterTimeLaw::slowDown(double factor) {
    for (double& time : timestamps) {
        time *= factor;
    }

    for (double& speedSquared : squaredSpeeds) {
        speedSquared /= factor * factor;
    }
}

// finds u(t) -- gives parameter position, speed, and acceleration at a given time
std::optional<ParameterState> ParameterTimeLaw::evaluate(double timeMs) const {
    const std::size_t sampleCount = parameters.size();

    // check time validity 
    if (!std::isfinite(timeMs) || timeMs < timestamps.front() || timeMs > timestamps.back()) {
        return std::nullopt;
    }

    // find the segment containing the requested time
    const auto nextTimestamp = std::upper_bound(timestamps.begin(), timestamps.end(), timeMs);
    const std::size_t segmentIndex = std::min(static_cast<std::size_t>(nextTimestamp - timestamps.begin() - 1), sampleCount - 2);

    // finds motion values at found interval
    const double squaredSpeed = squaredSpeeds[segmentIndex];
    const double nextSquaredSpeed = squaredSpeeds[segmentIndex + 1];
    const double deltaU = parameters[segmentIndex + 1] - parameters[segmentIndex];
    const double acceleration = (nextSquaredSpeed - squaredSpeed) / (2.0 * deltaU);
    const double startingSpeed = std::sqrt(squaredSpeed);
    const double endingSpeed = std::sqrt(nextSquaredSpeed);
    const double fraction = (timeMs - timestamps[segmentIndex]) / (timestamps[segmentIndex + 1] - timestamps[segmentIndex]);
    const double speed = std::lerp(startingSpeed, endingSpeed, fraction);
    const double distanceFraction = fraction * (startingSpeed + speed) / (startingSpeed + endingSpeed);

    // stores parameter position, speed, and acceleration within the segment
    ParameterState state{
        std::lerp(parameters[segmentIndex], parameters[segmentIndex + 1],
        std::clamp(distanceFraction, 0.0, 1.0)),
        speed,
        acceleration
    };

    // account for tolerances at the endpoint
    if (timeMs == timestamps.back()) {
        const double endingSquaredSpeed = squaredSpeeds.back();

        state.u = parameters.back();
        state.speed = std::sqrt(endingSquaredSpeed);

        if (endingSquaredSpeed == 0.0) {
            state.acceleration = 0.0;
        }
    }

    // check validity
    if (!std::isfinite(state.u) || state.u < 0.0 || state.u > 1.0 || !std::isfinite(state.speed) || state.speed < 0.0 || !std::isfinite(state.acceleration)) {
        return std::nullopt;
    }

    return state;
}

// takes u value and converts it to the corresponding time value (milliseconds)
std::optional<double> ParameterTimeLaw::timeAtU(double u) const {
    // check input validity
    if (!std::isfinite(u) || u < parameters.front() || u > parameters.back()) {
        return std::nullopt;
    }

    const auto upper = std::lower_bound(parameters.begin(), parameters.end(), u);
    const std::size_t upperIndex = static_cast<std::size_t>(upper - parameters.begin());

    // Return the stored timestamp for an exact grid match.
    if (*upper == u) {
        return timestamps[upperIndex];
    }

    // Find the interval containing u.
    const std::size_t lowerIndex = upperIndex - 1;
    const double deltaU = u - parameters[lowerIndex];
    const double fraction = deltaU / (parameters[upperIndex] - parameters[lowerIndex]);
    const double startSpeed = std::sqrt(squaredSpeeds[lowerIndex]);
    const double markerSpeed = std::sqrt(std::lerp(squaredSpeeds[lowerIndex], squaredSpeeds[upperIndex], fraction));

    // return the final time value for the corresponding u value
    return timestamps[lowerIndex] + 2000.0 * deltaU / (startSpeed + markerSpeed);
}
