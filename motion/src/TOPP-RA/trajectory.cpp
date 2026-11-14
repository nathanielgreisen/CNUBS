#include "trajectory.h"
#include <cmath>
#include <utility>

// returns planned robot motion for each given time state
std::optional<TrajectoryState> evaluateTrajectoryState(const EvaluatedPathing& sample, const ParameterState& parameterState) {
    // parameter values
    const double parameterSpeed = parameterState.speed;
    const double parameterAcceleration = parameterState.acceleration;
    const double squaredParameterSpeed = parameterSpeed * parameterSpeed;

    // position and heading values
    const Point& position = sample.position;
    const Point& firstDerivative = sample.firstDerivative;
    const Point& secondDerivative = sample.secondDerivative;
    const double heading = sample.heading;
    const HeadingDerivatives headingDerivatives = sample.headingDerivatives;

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
TrajectoryPlanResult planTrajectory(const DriveSettings& driveSettings, const PreparedSpline& spline, const HeadingSettings& headingSettings, 
    int sampleCount, double startingParameterSpeed, double endingParameterSpeed) {
        // check input validity
        if (!areKinematicSettingsValid(driveSettings)) {
            return PlanningError::InvalidDriveSettings;
        }
        if (!std::isfinite(startingParameterSpeed) || startingParameterSpeed < 0.0) {
            return PlanningError::InvalidStartingSpeed;
        }
        if (!std::isfinite(endingParameterSpeed) || endingParameterSpeed < 0.0) {
            return PlanningError::InvalidEndingSpeed;
        }

        // wheel constraints along the spline
        auto samples = samplePathConstraints(driveSettings, spline, headingSettings, sampleCount);

        // backward TOPP-RA pass
        const auto intervals = computeBackwardPass(samples, endingParameterSpeed);
        if (!intervals) {
            return PlanningError::BackwardPassFailed;
        }

        // forward TOPP-RA pass
        auto forwardResult = computeForwardPass(samples, *intervals, startingParameterSpeed);
        if (!forwardResult) {
            return PlanningError::ForwardPassFailed;
        }

        // arrival time at every sample
        auto timeLaw = ParameterTimeLaw::create(samples, *forwardResult);
        if (!timeLaw) {
            return PlanningError::TimestampCalculationFailed;
        }

        // TODO: check drive limits (TOPP-RA passes) inside each segment
        // right now we are only checking limits at the segment endpoints
        // in theory invalidities could also happen inside an interval

        // final packaged data
        return TrajectoryPlan{spline, headingSettings, std::move(*timeLaw)};
    }
