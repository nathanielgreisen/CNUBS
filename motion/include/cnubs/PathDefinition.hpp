#pragma once

#include "cnubs/QuarticCNUBS.hpp"
#include "cnubs/HeadingProfile.hpp"

namespace cnubs {

// The reusable input to motion planning. No editor or display state belongs here.
struct PathDefinition {
    QuarticCNUBS spline;
    HeadingPlan headingPlan;
};

} // namespace cnubs
