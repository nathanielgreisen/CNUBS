#include "cnubs/PathEditing.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace cnubs;
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
int main() {
    try {
        QuarticCNUBS inserted;
        require(inserted.insertKnot(.5), "First insertion succeeds");
        const auto savedKnots = inserted.knots();
        const auto savedPoints = inserted.controlPoints();
        for (double u : {.5, .5 + QuarticCNUBS::KnotEpsilon / 2,
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
            require(!inserted.insertKnot(u), "Duplicate, near-duplicate and non-finite insertions fail");
            require(inserted.knots() == savedKnots && inserted.controlPoints() == savedPoints,
                    "Failed insertion leaves the curve unchanged");
            require(inserted.isValid(), "Rejected insertion preserves validity");
        }
        require(inserted.insertKnot(.75), "Another distinct insertion succeeds");
        for (double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
            for (size_t i = 0; i < savedKnots.size(); ++i) {
                QuarticCNUBS invalid(savedPoints, savedKnots);
                auto knots = savedKnots;
                knots[i] = bad;
                invalid.setKnots(knots);
                require(!invalid.isValid(), "Non-finite knot rejected at every position");
            }
            require(!PathEditing::editInteriorKnot(inserted, 0, bad), "Non-finite editor knot rejected");
        }
        PathDefinition path;
        path.headingPlan.initialHeadingDeg = 170;
        path.headingPlan.sections = {{1, HeadingMode::Linear, -170}};
        const HeadingProfile before(path.spline, path.headingPlan);
        const auto split = PathEditing::splitHeading(path, .4);
        require(split.has_value() && split->followingSection == 1, "Split identifies the following section");
        const HeadingProfile after(path.spline, split->plan);
        for (int i = 0; i <= 100; ++i)
            require(std::abs(before.evaluate(i/100.0).angle-after.evaluate(i/100.0).angle) < 1e-12,
                    "Splitting a linear section preserves its headings, including angle wrapping");
        require(path.headingPlan.sections.size() == 1, "Editing returns a new plan for undo snapshots");
        require(!PathEditing::splitHeading(path, 0), "Cannot split at a section endpoint");
        require(!PathEditing::removeHeading(path.headingPlan, 0), "Cannot remove the last heading section");
        const auto removed = PathEditing::removeHeading(split->plan, 1);
        require(removed && removed->sections.size() == 1 && removed->sections.front().endU == 1,
                "Removing a section preserves complete domain coverage");

        auto spline = path.spline;
        const auto originalKnots = spline.knots();
        require(PathEditing::movePoint(spline, 1, {12,34}), "Move an existing point");
        require(spline.knots() == originalKnots, "Moving a point preserves knots");
        require(!PathEditing::movePoint(spline, -1, {}), "Invalid point index is rejected");
        require(PathEditing::addPoint(spline, KnotMode::OpenUniform, 2, {1,2}), "Add a point");
        require(spline.pointCount() == 6 && spline.knotCount() == 11 && spline.isValid(), "Add regenerates valid knots");
        require(!PathEditing::editInteriorKnot(spline, 0, 1), "Knot edits preserve existing ordering policy");
        auto knots = PathEditing::editInteriorKnot(spline, 0, .3);
        require(knots && (*knots)[5] == .3 && spline.knots()[5] == .5, "Knot editing returns a new vector");
        require(PathEditing::removePoint(spline, KnotMode::ChordLength, 2), "Remove a point");
        require(spline.pointCount() == 5 && spline.isValid(), "Remove regenerates valid knots");
        require(!PathEditing::removePoint(spline, KnotMode::ChordLength, 0), "Minimum point count is preserved");
        std::cout << "Reusable path editing and existing heading policies passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
}
