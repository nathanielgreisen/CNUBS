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

// Exact quadrature: on each intersection the source position is quadratic and
// the kernel is quadratic, so three Gauss points integrate every term exactly.
// Integrating locally avoids cancellation of large fifth-power hinge terms.
ParameterState ParameterTimeLaw::evaluateSmoothed(double timeMs) const {
    const double h = smoothingWindowMs / 3000.0; // three box widths in seconds
    const double center = timeMs / 1000.0 - 1.5 * h;
    const double originalEnd = timestamps.back() / 1000.0;
    const double cuts[]{center-1.5*h, center-.5*h, center+.5*h, center+1.5*h};
    constexpr double nodes[]{-.774596669241483377, 0, .774596669241483377};
    constexpr double weights[]{5.0/9.0, 8.0/9.0, 5.0/9.0};
    ParameterState result{0,0,0,0};
    auto integrate = [&](double lo, double hi, std::size_t segment, bool afterEnd) {
        if (hi <= lo) return;
        const double mid = .5 * (lo+hi), half = .5 * (hi-lo);
        for (int j = 0; j < 3; ++j) {
            const double sourceTime = mid + half * nodes[j];
            const double z = (center-sourceTime)/h, az = std::abs(z);
            const double kernel = az <= .5 ? (.75-z*z)/h : .5*(1.5-az)*(1.5-az)/h;
            const double kernelDerivative = az <= .5 ? -2*z/(h*h) : -std::copysign((1.5-az)/(h*h),z);
            double position = parameters.back(), speed = 0, acceleration = 0;
            if (!afterEnd) {
                const double dt = sourceTime - timestamps[segment]/1000.0;
                acceleration = segmentAccelerations[segment];
                speed = segmentSpeeds[segment] + acceleration*dt;
                position = parameters[segment] + segmentSpeeds[segment]*dt + .5*acceleration*dt*dt;
            }
            const double weight = half*weights[j];
            result.u += weight*kernel*position;
            result.speed += weight*kernel*speed;
            result.acceleration += weight*kernel*acceleration;
            result.jerk += weight*kernelDerivative*acceleration;
        }
    };
    // The normalized path stays at u=0 before it starts and u=1 after it ends.
    for (int piece = 0; piece < 3; ++piece) {
        const double lo = std::max(0.0,cuts[piece]);
        const double hi = std::min(originalEnd,cuts[piece+1]);
        if (hi > lo) {
            auto next = std::upper_bound(timestamps.begin(),timestamps.end(),lo*1000.0);
            std::size_t i = std::min(std::size_t(next-timestamps.begin()-1),segmentSpeeds.size()-1);
            while (i < segmentSpeeds.size() && timestamps[i]/1000.0 < hi) {
                integrate(std::max(lo,timestamps[i]/1000.0),std::min(hi,timestamps[i+1]/1000.0),i,false);
                ++i;
            }
        }
        integrate(std::max(originalEnd,cuts[piece]),cuts[piece+1],0,true);
    }
    // Public trajectories cover [0,1]. Reject smoothing of other domains rather
    // than silently inventing their constant extension.
    result.u = std::clamp(result.u,parameters.front(),parameters.back());
    result.speed = std::max(0.0,result.speed);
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
    const double h = smoothingWindowMs/3.0;
    for (double t : timestamps) for (double offset : {0.0,h,2*h,3*h}) {
        result.push_back(std::clamp((t+offset)*timeScale,0.0,duration()));
    }
    return result;
}
