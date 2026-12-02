#include "smoothTiming.h"
#include <algorithm>
#include <cmath>
#include <limits>

std::optional<ParameterTimeLaw> createSmoothTimeLaw(const PreparedSpline& spline,
    const HeadingSettings& heading, const DriveSettings& settings,
    const ParameterTimeLaw& original, std::uint32_t samplePeriodMs) {
    if (!samplePeriodMs || !areKinematicSettingsValid(settings) || !areVoltageSettingsValid(settings)) return std::nullopt;
    auto smooth = original.smoothed(settings.smoothingWindowMs);
    if (!smooth) return std::nullopt;
    const auto kinematics = prepareDriveKinematics(settings);
    double scale = 1.0;
    auto check = [&](const ParameterState& state, float u) {
        const auto coefficients = calculateWheelPathCoefficients(kinematics,evaluatePathing(spline,u,heading));
        for (std::size_t i = 0; i < settings.wheels.size(); ++i) {
            const auto& wheel = settings.wheels[i];
            const double c = coefficients.speedCoefficient[i];
            const double cp = coefficients.speedCoefficientDerivative[i];
            const double cpp = coefficients.speedCoefficientSecondDerivative[i];
            const double speed = c*state.speed;
            const double acceleration = c*state.acceleration + cp*state.speed*state.speed;
            const double jerk = c*state.jerk + 3*cp*state.speed*state.acceleration + cpp*state.speed*state.speed*state.speed;
            if (!std::isfinite(speed) || !std::isfinite(acceleration) || !std::isfinite(jerk)) return false;
            if (wheel.maxSpeed == 0 && std::abs(speed) > 1e-12) return false;
            if (wheel.maxSpeed > 0) scale = std::max(scale,std::abs(speed)/(.98*wheel.maxSpeed));
            // speeding up (acceleration in the direction of travel) vs slowing down
            const bool speedingUp = acceleration * speed >= 0.0;
            const double accelerationLimit = speedingUp ? wheel.maxAcceleration : -wheel.minAcceleration;
            if (accelerationLimit == 0 && std::abs(acceleration) > 1e-12) return false;
            if (accelerationLimit > 0) scale = std::max(scale,std::sqrt(std::abs(acceleration)/(.98*accelerationLimit)));
            scale = std::max(scale,std::cbrt(std::abs(jerk)/(.95*wheel.maxJerk)));
            // Conservative for either friction direction, including reversals.
            // Time stretch s divides speed/acceleration/jerk by s/s²/s³.
            const double available = .99*settings.maximumVoltage - wheel.kS;
            if (available <= 0) return false;
            const double velocityVoltage = wheel.kV*speed;
            const double accelerationVoltage = wheel.kA*acceleration;
            auto peak = [&](double inverseScale) {
                double value = std::abs(velocityVoltage*inverseScale + accelerationVoltage*inverseScale*inverseScale);
                if (accelerationVoltage != 0) {
                    const double vertex = -velocityVoltage/(2*accelerationVoltage);
                    if (vertex > 0 && vertex < inverseScale) value = std::max(value,
                        std::abs(velocityVoltage*vertex+accelerationVoltage*vertex*vertex));
                }
                return value;
            };
            // Check every slower scale too: braking cancellation can diminish
            // when stretching time. Preserve its sign instead of adding the
            // magnitudes and unnecessarily slowing an otherwise feasible plan.
            if (peak(1.0) > available) {
                double lo = 0, hi = 1;
                for (int iteration = 0; iteration < 48; ++iteration) {
                    const double mid = .5*(lo+hi);
                    if (peak(mid) <= available) lo = mid; else hi = mid;
                }
                if (lo == 0) return false;
                scale = std::max(scale,1.0/lo);
            }
        }
        return std::isfinite(scale);
    };
    auto checkTime = [&](double t) {
        const auto state = smooth->evaluate(t);
        return state && check(*state,static_cast<float>(state->u));
    };
    // Include interiors and smoothing polynomial breakpoints, not just the old
    // TOPP-RA endpoints. Margins cover sampling/numerical error in regular paths.
    constexpr int subdivisions = 4096;
    for (int i = 0; i <= subdivisions; ++i) {
        if (!checkTime(smooth->duration()*i/subdivisions)) return std::nullopt;
    }
    auto times = smooth->criticalTimes();
    std::sort(times.begin(),times.end());
    for (std::size_t i = 0; i < times.size(); ++i) {
        if (!checkTime(times[i])) return std::nullopt;
        if (i && !checkTime(.5*(times[i-1]+times[i]))) return std::nullopt;
    }
    // Tangent heading on a quartic spline can have one-sided jerk at knots.
    for (float knot : spline.curve(0).knots) {
        if (knot <= 0 || knot >= 1) continue;
        double lo = 0, hi = smooth->duration();
        for (int iteration = 0; iteration < 48; ++iteration) {
            const double mid = .5*(lo+hi);
            const auto state = smooth->evaluate(mid);
            if (!state) return std::nullopt;
            if (state->u < knot) lo = mid; else hi = mid;
        }
        const auto state = smooth->evaluate(.5*(lo+hi));
        if (!state || !check(*state,std::nextafter(knot,0.0f)) || !check(*state,knot) ||
            !check(*state,std::nextafter(knot,1.0f))) return std::nullopt;
    }
    // TRJ1 has no timestamps. Stretch to an exact row boundary instead of
    // appending a short final interval that V5 would incorrectly hold for 10 ms.
    const double durationMs = std::ceil(smooth->duration()*scale/samplePeriodMs)*samplePeriodMs;
    if (!std::isfinite(durationMs) || durationMs > std::numeric_limits<std::uint32_t>::max()) return std::nullopt;
    return smooth->stretchedTo(durationMs);
}
