#pragma once

#include "editor/motion/PathDefinition.hpp"
#include "editor/motion/KnotGenerator.hpp"
#include <optional>
#include <cstddef>

namespace cnubs {

struct HeadingSplit {
    HeadingPlan plan;
    std::size_t followingSection;
};

// Reusable editing operations. These preserve the editor's existing policies;
// callers own presentation, selection, undo history and persistence.
class PathEditing {
public:
    static bool movePoint(QuarticCNUBS& spline, int index, const Vec2& position);
    static bool addPoint(QuarticCNUBS& spline, KnotMode mode, int index, const Vec2& position);
    static bool removePoint(QuarticCNUBS& spline, KnotMode mode, int index);
    static std::optional<std::vector<double>> editInteriorKnot(
        const QuarticCNUBS& spline, int index, double value);
    static std::optional<HeadingSplit> splitHeading(const PathDefinition& path, double u);
    static std::optional<HeadingPlan> removeHeading(const HeadingPlan& plan, int index);
};

} // namespace cnubs
