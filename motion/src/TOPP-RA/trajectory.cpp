#include "trajectory.h"
#include <cmath>
#include <utility>

// returns planned robot motion for each given time state
std::optional<TrajectoryState> evaluateTrajectoryState(const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& headingSettings, const ParameterState& parameterState) {
    // validate inputs
    if (!std::isfinite(parameterState.u) || parameterState.u < 0.0 || parameterState.u > 1.0 || !std::isfinite(parameterState.speed) ||
        parameterState.speed < 0.0 || !std::isfinite(parameterState.acceleration)) {
            return std::nullopt;
        }

    // parameter values
    const float u = static_cast<float>(parameterState.u);
    const double parameterSpeed = parameterState.speed;
    const double parameterAcceleration = parameterState.acceleration;
    const double squaredParameterSpeed = parameterSpeed * parameterSpeed;

    // position and heading values
    const Point position = evaluateSinglePoint(controlPoints, knots, u);
    const Point firstDerivative = evaluatePositionDerivatives(controlPoints, knots, u, 1);
    const Point secondDerivative = evaluatePositionDerivatives(controlPoints, knots, u, 2);
    const double heading = calculateHeading(controlPoints, knots, headingSettings, u, position);
    const HeadingDerivatives headingDerivatives = evaluateHeadingDerivatives(controlPoints, knots, headingSettings, u, position);

    TrajectoryState state{};

    state.x = position.x;
    state.y = position.y;
    state.heading = heading;

    // convert derivatives with respect to u to velocities
    state.velocityX = firstDerivative.x * parameterSpeed;
    state.velocityY = firstDerivative.y * parameterSpeed;
    state.angularVelocity = headingDerivatives.first * parameterSpeed;

    // convert derivatives with respect to u to accelerations
    state.accelerationX = secondDerivative.x * squaredParameterSpeed + firstDerivative.x * parameterAcceleration;
    state.accelerationY = secondDerivative.y * squaredParameterSpeed + firstDerivative.y * parameterAcceleration;
    state.angularAcceleration = headingDerivatives.second * squaredParameterSpeed + headingDerivatives.first * parameterAcceleration;

    // check validities
    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.heading) || !std::isfinite(state.velocityX) || !std::isfinite(state.velocityY) || !std::isfinite(state.angularVelocity) ||
        !std::isfinite(state.accelerationX) || !std::isfinite(state.accelerationY) || !std::isfinite(state.angularAcceleration)) {
            return std::nullopt;
        }

    return state;
}

// combines all TOPP-RA planning steps and returns the planned trajectory data
std::optional<TrajectoryPlan> planTrajectory(const DriveSettings& driveSettings, const std::vector<Point>& controlPoints, const std::vector<float>& knots, const HeadingSettings& headingSettings, 
    int sampleCount, double startingParameterSpeed, double endingParameterSpeed) {
        // check input validity
        if (sampleCount < 2 || !std::isfinite(startingParameterSpeed) || startingParameterSpeed < 0.0 || !std::isfinite(endingParameterSpeed) || endingParameterSpeed < 0.0) {
            return std::nullopt;
        }

        // 1. calculate wheel constraints along the spline
        auto samples = samplePathConstraints(driveSettings, controlPoints, knots, headingSettings, sampleCount);

        // 2. complete backward TOPP-RA pass
        const auto intervals = computeBackwardPass(samples, endingParameterSpeed);

        if (!intervals) {
            return std::nullopt;
        }

        // 3. complete forward TOPP-RA pass
        auto forwardResult = computeForwardPass(samples, *intervals, startingParameterSpeed);

        if (!forwardResult) {
            return std::nullopt;
        }

        // 4. calculate arrival time at every sample
        auto timestamps = computeTimestamps(samples, *forwardResult);

        if (!timestamps) {
            return std::nullopt;
        }

        // 5. return final packaged data together
        return TrajectoryPlan{controlPoints, knots, headingSettings, std::move(samples), std::move(*forwardResult), std::move(*timestamps)};
    }
