#include "trajectory.h"
#include <cmath>
#include <utility>

// combines all TOPP-RA planning steps and returns the planned trajectory data
TrajectoryResult planTrajectory(const DriveSettings& driveSettings, const PreparedSpline& spline, const HeadingSettings& headingSettings, 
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
        auto timeLaw = ParameterTimeLaw::create(samples, std::move(*forwardResult));
        if (!timeLaw) {
            return PlanningError::TimestampCalculationFailed;
        }

        // TODO: check drive limits (TOPP-RA passes) inside each segment
        // right now we are only checking limits at the segment endpoints
        // in theory invalidities could also happen inside an interval

        // final packaged data
        return Trajectory{spline, headingSettings, driveSettings, std::move(*timeLaw)};
    }
