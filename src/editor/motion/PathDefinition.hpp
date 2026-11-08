#pragma once

#include "editor/motion/QuarticCNUBS.hpp"
#include "editor/motion/HeadingProfile.hpp"

namespace cnubs {

// Editable visualizer geometry and heading sections, adapted to the motion API.
struct PathDefinition {
    QuarticCNUBS spline;
    HeadingPlan headingPlan;
};

} // namespace cnubs
