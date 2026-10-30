#pragma once

#include "QuarticCNUBS.hpp"
#include "KnotGenerator.hpp"
#include "HeadingProfile.hpp"
#include <string>

namespace cnubs {

struct SplineDisplayOptions {
    bool showCurve{true};
    bool showControlPoints{true};
    bool showControlPolygon{true};
    bool showPointIndices{true};
    bool showKnots{false};
    bool showSampleMarkers{false};
    bool showCurvature{false};
    bool showTangent{true};
};

/**
 * @brief Representation of a single editable quartic CNUBS spline in the project.
 */
struct SplineData {
    std::string id;
    std::string name{"Spline 1"};
    bool visible{true};
    bool locked{false};

    // Styling
    std::string curveColor{"#2196F3"};         // Material Blue
    std::string controlPointColor{"#FF9800"};   // Material Orange
    std::string polygonColor{"#78909C"};        // Blue Grey
    double curveThickness{0.8};

    // Knot mode
    KnotMode knotMode{KnotMode::ManualNonUniform};

    // The mathematical spline engine
    QuarticCNUBS spline;
    HeadingPlan headingPlan;

    // Display options
    SplineDisplayOptions displayOptions;

    static SplineData createDefault(const std::string& splineId, const std::string& splineName) {
        SplineData data;
        data.id = splineId;
        data.name = splineName;
        data.spline = QuarticCNUBS(); // 5 default points
        data.knotMode = KnotMode::ManualNonUniform;
        return data;
    }
};

} // namespace cnubs
