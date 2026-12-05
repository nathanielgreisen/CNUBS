#pragma once
#include "linearization.h"

// discrete model (what will be the error be a specific time in the future)

struct DiscreteLinearModel  {
    StateMatrix A;
    InputMatrix B;
};

DiscreteLinearModel discretizeRobotModel(const ContinuousLinearModel& continuous, double intervalSeconds); 
