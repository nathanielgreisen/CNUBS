#include "trajectory.h"
#include <cmath>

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
    const HeadingDerivatives HeadingDerivatives = evaluateHeadingDerivatives(controlPoints, knots, headingSettings, u, position);

    TrajectoryState state{};

    state.x = position.x;
    state.y = position.y;
    state.heading = heading;

    // convert derivatives with respect to u to velocities
    state.velocityX = firstDerivative.x * parameterSpeed;
    state.velocityY = firstDerivative.y * parameterSpeed;
    state.angularVelocity = HeadingDerivatives.first * parameterSpeed;

    // convert derivatives with respect to u to accelerations
    state.accelerationX = secondDerivative.x * squaredParameterSpeed + firstDerivative.x * parameterAcceleration;
    state.accelerationY = secondDerivative.y * squaredParameterSpeed + firstDerivative.y * parameterAcceleration;
    state.angularAcceleration = HeadingDerivatives.second * squaredParameterSpeed + HeadingDerivatives.first * parameterAcceleration;

    // check validities
    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.heading) || !std::isfinite(state.velocityX) || !std::isfinite(state.velocityY) || !std::isfinite(state.angularVelocity) ||
        !std::isfinite(state.accelerationX) || !std::isfinite(state.accelerationY) || !std::isfinite(state.angularAcceleration)) {
            return std::nullopt;
        }

    return state;
}
