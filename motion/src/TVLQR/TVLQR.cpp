#include "TVLQR.h"
#include <Eigen/Cholesky>
#include <cmath>

// calculates the gain for how strongly each motor should respond to the different types of errors 
std::optional<RiccatiStepResult> calculateRiccatiStep(const DiscreteLinearModel& model, const StateMatrix& nextCostToGo, const StateMatrix& stateCost, const VoltageCostMatrix& voltageCost) {
    const Eigen::Matrix<double, 8, 6> inputFutureCost = model.B.transpose() * nextCostToGo;
    const VoltageCostMatrix correctionCost = voltageCost + inputFutureCost * model.B;
    const FeedbackGainMatrix stateCorrectionRelationship = inputFutureCost * model.A;
    const Eigen::LLT<VoltageCostMatrix> solver(correctionCost);

    // check the factorization validity
    if (solver.info() != Eigen::Success) {
        return std::nullopt;
    }

    RiccatiStepResult result;
    result.correctionCost = correctionCost;

    // calculates the gain matrix
    result.gain = solver.solve(stateCorrectionRelationship);

    // check the gain validity
    if (!result.gain.allFinite()) {
        return std::nullopt;
    }

    const StateMatrix correctedTransition = model.A - model.B * result.gain;

    // combines the costs of the current state error, the future error, and the voltage correction
    result.costToGo = stateCost + correctedTransition.transpose() * nextCostToGo * correctedTransition + result.gain.transpose() * voltageCost * result.gain;
    result.costToGo = (0.5 * (result.costToGo + result.costToGo.transpose()).eval());

    if (!result.costToGo.allFinite()) {
        return std::nullopt;
    }
    
    // returns the final 8x6 gain matrix
    return result;
}

// returns an 8x6 gain matrix and an 8x8 correction cost matrix per interval
std::optional<std::vector<TVLQRIntervalResult>> calculateTVLQRGains(std::span<const TVLQRInterval> intervals, const TVLQRWeights& weights) {
    std::vector<TVLQRIntervalResult> gains(intervals.size());
    StateMatrix nextCostToGo = weights.endingError;

    // loops backwards to find how error at one point effects the correction for the rest of the trajectory
    for (std::size_t remaining = intervals.size(); remaining > 0; remaining--) {
        const std::size_t i = remaining - 1;
        const TVLQRInterval& interval = intervals[i];
        const double dt = interval.durationSeconds;

        // check validity
        if (!std::isfinite(dt) || dt <= 0.0) {
            return std::nullopt;
        }

        // determines how much the current interval effects the total cost
        const StateMatrix stateCost = weights.stateError * dt;
        const VoltageCostMatrix voltageCost = weights.voltageCorrection * dt;
        const auto step = calculateRiccatiStep(interval.model, nextCostToGo, stateCost, voltageCost);

        if (!step) {
            return std::nullopt;
        }

        gains[i] = {step->gain, step->correctionCost};
        nextCostToGo = step->costToGo;
    }

    return gains;
}
