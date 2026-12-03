#include "TVLQR.h"
#include <Eigen/Cholesky>

// calculates the gain for how strongly each motor should respond the the different types of errors 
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

    // calcuates the gain matrix
    result.gain = solver.solve(stateCorrectionRelationship);

    // check the gain validity
    if (!result.gain.allFinite()) {
        return std::nullopt;
    }

    const StateMatrix correctedTransition = model.A - model.B * result.gain;

    // combines the costs of hte current state error, the future error, and the voltage correction
    result.costToGo = stateCost + correctedTransition.transpose() * nextCostToGo * correctedTransition + result.gain.transpose() * voltageCost * result.gain;
    result.costToGo = (0.5 * (result.costToGo + result.costToGo.transpose()).eval());

    if (!result.costToGo.allFinite()) {
        return std::nullopt;
    }
    
    // returns the final 8x6 gain matrix
    return result;
}
