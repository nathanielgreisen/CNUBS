#include "timeParameterization.h"
#include <cmath>
#include <utility>
#include <algorithm>

// returns a vector of the arrival timestamp at each sample (201 samples gives 201 timestamps)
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
    if (samples.size() < 2 || squaredSpeeds.size() != samples.size()) return std::nullopt;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (!std::isfinite(samples[i].u) || samples[i].u < 0 || samples[i].u > 1 ||
            !std::isfinite(squaredSpeeds[i]) || squaredSpeeds[i] < 0) return std::nullopt;
    }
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
    for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
        result.segmentSpeeds.push_back(std::sqrt(result.squaredSpeeds[i]));
        result.segmentAccelerations.push_back((result.squaredSpeeds[i+1] - result.squaredSpeeds[i]) /
            (2.0 * (result.parameters[i+1] - result.parameters[i])));
    }

    return result;
}

double ParameterTimeLaw::duration() const {
    if (targetDurationMs > 0) return targetDurationMs;
    return (timestamps.back() + smoothingWindowMs) * timeScale;
}

// finds u(t) -- gives parameter position, speed, and acceleration at a given time
std::optional<ParameterState> ParameterTimeLaw::evaluateOriginal(double timeMs) const {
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
    const double elapsedTime = timeMs - timestamps[segmentIndex];

    // stores parameter position, speed, and acceleration within the segment
    ParameterState state{
        static_cast<double>(parameters[segmentIndex]) + startingSpeed * elapsedTime / 1000.0 + 0.5 * acceleration * elapsedTime * elapsedTime / 1000000.0, 
        startingSpeed + acceleration * elapsedTime / 1000.0,
        acceleration
    };

    // account for tolerances at the endpoint
    if (timeMs == timestamps.back()) {
        const double endingSquaredSpeed = squaredSpeeds.back();

        state.u = parameters.back();
        state.speed = std::sqrt(endingSquaredSpeed);
    }

    // check validity
    if (!std::isfinite(state.u) || state.u < 0.0 || state.u > 1.0 || !std::isfinite(state.speed) || state.speed < 0.0 || !std::isfinite(state.acceleration)) {
        return std::nullopt;
    }

    return state;
}

std::optional<ParameterTimeLaw> ParameterTimeLaw::smoothed(double windowMs) const {
    if (!std::isfinite(windowMs) || windowMs <= 0 || smoothingWindowMs != 0 ||
        squaredSpeeds.front() != 0 || squaredSpeeds.back() != 0 || parameters.front() != 0 || parameters.back() != 1) return std::nullopt;
    auto result = *this;
    result.smoothingWindowMs = windowMs;
    result.targetDurationMs = 0;
    return result;
}

std::optional<ParameterTimeLaw> ParameterTimeLaw::stretchedTo(double durationMs) const {
    if (!std::isfinite(durationMs) || durationMs < duration()) return std::nullopt;
    auto result = *this;
    result.timeScale = durationMs / (timestamps.back()+smoothingWindowMs);
    result.targetDurationMs = durationMs;
    return result;
}

// Single moving average (box kernel) of width W over [t - W, t].
// Acceleration becomes trapezoidal with constant-jerk ramps: a step dA in the original
// acceleration turns into a ramp with jerk exactly dA / W (the 3-box B-spline gives 2.25x that).
// Before the start the path is at u=0; after the end it is at u=1.
ParameterState ParameterTimeLaw::evaluateSmoothed(double timeMs) const {
    const double W = smoothingWindowMs / 1000.0;
    const double T = timestamps.back() / 1000.0;
    // source state (u, du/dt, d2u/dt2) at time s (seconds), right-continuous acceleration
    auto source = [&](double s) -> ParameterState {
        if (s <= 0.0) return {parameters.front(), 0.0, 0.0, 0.0};
        if (s >= T) return {parameters.back(), 0.0, 0.0, 0.0};
        auto next = std::upper_bound(timestamps.begin(), timestamps.end(), s * 1000.0);
        std::size_t i = std::min(static_cast<std::size_t>(next - timestamps.begin() - 1), segmentSpeeds.size() - 1);
        const double dt = s - timestamps[i] / 1000.0;
        const double a = segmentAccelerations[i];
        return {parameters[i] + segmentSpeeds[i] * dt + 0.5 * a * dt * dt, segmentSpeeds[i] + a * dt, a, 0.0};
    };
    // exact integral of u(s) over [lo, hi]
    auto integral = [&](double lo, double hi) {
        double total = 0.0;
        if (lo < 0.0) { total += 0.0; lo = 0.0; }
        if (hi > T) { total += parameters.back() * (hi - std::max(lo, T)); hi = T; }
        if (hi <= lo) return total;
        auto next = std::upper_bound(timestamps.begin(), timestamps.end(), lo * 1000.0);
        std::size_t i = std::min(static_cast<std::size_t>(next - timestamps.begin() - 1), segmentSpeeds.size() - 1);
        while (i < segmentSpeeds.size() && timestamps[i] / 1000.0 < hi) {
            const double t0 = timestamps[i] / 1000.0;
            const double a0 = std::max(lo, t0) - t0, b0 = std::min(hi, timestamps[i + 1] / 1000.0) - t0;
            if (b0 > a0) {
                const double v = segmentSpeeds[i], acc = segmentAccelerations[i];
                auto F = [&](double x) { return parameters[i] * x + 0.5 * v * x * x + acc * x * x * x / 6.0; };
                total += F(b0) - F(a0);
            }
            ++i;
        }
        return total;
    };
    const double t = timeMs / 1000.0;
    const ParameterState now = source(t), before = source(t - W);
    ParameterState result{integral(t - W, t) / W, (now.u - before.u) / W, (now.speed - before.speed) / W,
                          (now.acceleration - before.acceleration) / W};
    result.u = std::clamp(result.u, parameters.front(), parameters.back());
    result.speed = std::max(0.0, result.speed);
    return result;
}

std::optional<ParameterState> ParameterTimeLaw::evaluate(double timeMs) const {
    if (!std::isfinite(timeMs) || timeMs < 0 || timeMs > duration()) return std::nullopt;
    if (smoothingWindowMs == 0) {
        auto result = evaluateOriginal(timeMs == duration() ? timestamps.back() : timeMs/timeScale);
        if (result) { result->speed /= timeScale; result->acceleration /= timeScale*timeScale; }
        return result;
    }
    if (timeMs == 0) return ParameterState{parameters.front(),0,0,0};
    if (timeMs == duration()) return ParameterState{parameters.back(),0,0,0};
    auto result = evaluateSmoothed(timeMs/timeScale);
    result.speed /= timeScale;
    result.acceleration /= timeScale*timeScale;
    result.jerk /= timeScale*timeScale*timeScale;
    if (!std::isfinite(result.u) || !std::isfinite(result.speed) ||
        !std::isfinite(result.acceleration) || !std::isfinite(result.jerk)) return std::nullopt;
    return result;
}

std::vector<double> ParameterTimeLaw::criticalTimes() const {
    std::vector<double> result;
    if (smoothingWindowMs == 0) {
        for (double t : timestamps) result.push_back(std::clamp(t*timeScale,0.0,duration()));
        return result;
    }
    for (double t : timestamps) for (double offset : {0.0,smoothingWindowMs}) {
        result.push_back(std::clamp((t+offset)*timeScale,0.0,duration()));
    }
    return result;
}
