#pragma once
#include "discretization.h"
#include <optional>

// final gain matrix returned to frontend
using FeedbackGainMatrix = Eigen::Matrix<double, 8, 6>;

// stores the voltages weights for all eight drive motors
using VoltageCostMatrix = Eigen::Matrix<double, 8, 8>;

struct TVLQRWeights {
    StateMatrix stateError = StateMatrix::Identity();

    VoltageCostMatrix voltageCorrection = VoltageCostMatrix::Identity();

    StateMatrix endingError = StateMatrix::Identity();
};

struct RiccatiStepResult {
    FeedbackGainMatrix gain;
    StateMatrix costToGo;
};

std::optional<RiccatiStepResult> calculateRiccatiStep(const DiscreteLinearModel& model, const StateMatrix& nextCostToGo, const StateMatrix& statecost, const VoltageCostMatrix& voltageCost);
