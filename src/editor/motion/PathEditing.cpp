#include "editor/motion/PathEditing.hpp"
#include <cmath>
#include <numbers>

namespace cnubs {
namespace {
void regenerateKnots(QuarticCNUBS& spline, KnotMode mode) {
    const auto& points = spline.controlPoints();
    spline.setKnots(mode == KnotMode::ChordLength
        ? KnotGenerator::generateChordLength(points)
        : KnotGenerator::generateOpenUniform(static_cast<int>(points.size())));
}
}

bool PathEditing::movePoint(QuarticCNUBS& spline, int index, const Vec2& position) {
    auto points = spline.controlPoints();
    if (index < 0 || index >= static_cast<int>(points.size())) return false;
    points[index] = position;
    spline.setControlPoints(std::move(points));
    return true;
}

bool PathEditing::addPoint(QuarticCNUBS& spline, KnotMode mode, int index, const Vec2& position) {
    auto points = spline.controlPoints();
    if (index < 0 || index > static_cast<int>(points.size())) return false;
    points.insert(points.begin() + index, position);
    spline.setControlPoints(std::move(points));
    regenerateKnots(spline, mode);
    return true;
}

bool PathEditing::removePoint(QuarticCNUBS& spline, KnotMode mode, int index) {
    auto points = spline.controlPoints();
    if (points.size() <= 5 || index < 0 || index >= static_cast<int>(points.size())) return false;
    points.erase(points.begin() + index);
    spline.setControlPoints(std::move(points));
    regenerateKnots(spline, mode);
    return true;
}

std::optional<std::vector<double>> PathEditing::editInteriorKnot(
    const QuarticCNUBS& spline, int index, double value) {
    if (!std::isfinite(value) || index < 0 || index >= spline.interiorKnotCount()) return std::nullopt;
    auto knots = spline.knots();
    const int knotIndex = 5 + index;
    if (value <= knots[knotIndex-1] + 1e-9 || value >= knots[knotIndex+1] - 1e-9)
        return std::nullopt;
    knots[knotIndex] = value;
    return knots;
}

std::optional<HeadingSplit> PathEditing::splitHeading(const PathDefinition& path, double u) {
    auto plan = path.headingPlan;
    double start = path.spline.domainMin();
    for (size_t i = 0; i < plan.sections.size(); ++i) {
        if (u >= start + 0.0001 && u <= plan.sections[i].endU - 0.0001) {
            auto first = plan.sections[i];
            first.endU = u;
            const HeadingProfile profile(path.spline, path.headingPlan);
            if (first.mode == HeadingMode::Linear && profile.valid())
                first.endHeadingDeg = std::remainder(
                    profile.evaluate(u).angle * 180.0 / std::numbers::pi, 360.0);
            plan.sections.insert(plan.sections.begin() + static_cast<std::ptrdiff_t>(i), first);
            return HeadingSplit{std::move(plan), i+1};
        }
        start = plan.sections[i].endU;
    }
    return std::nullopt;
}

std::optional<HeadingPlan> PathEditing::removeHeading(const HeadingPlan& original, int index) {
    if (original.sections.size() <= 1 || index < 0 || index >= static_cast<int>(original.sections.size()))
        return std::nullopt;
    auto plan = original;
    if (index > 0) plan.sections[index-1].endU = plan.sections[index].endU;
    plan.sections.erase(plan.sections.begin() + index);
    return plan;
}

} // namespace cnubs
