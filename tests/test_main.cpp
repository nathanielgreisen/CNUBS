#include <iostream>
#include <vector>
#include <cmath>
#include <string>
#include <sstream>
#include <cassert>

#include "../src/core/Vec2.hpp"
#include "../src/core/QuarticCNUBS.hpp"
#include "../src/core/KnotGenerator.hpp"
#include "../src/core/ArcLengthTable.hpp"
#include "../src/core/SplineDocument.hpp"
#include "../src/core/ProjectSerializer.hpp"
#include "../src/core/ExportService.hpp"
#include "../src/core/FieldTransform.hpp"

using namespace cnubs;

static int g_passCount = 0;
static int g_failCount = 0;

#define TEST_ASSERT(cond, msg) \
    do { \
        if (!(cond)) { \
            std::cerr << "  FAILED: " << msg << " (" << __FILE__ << ":" << __LINE__ << ")\n"; \
            return false; \
        } \
    } while (0)

#define RUN_TEST(func, name) \
    do { \
        std::cout << "[RUNNING] " << name << " ... "; \
        if (func()) { \
            std::cout << "PASSED\n"; \
            g_passCount++; \
        } else { \
            std::cout << "FAILED\n"; \
            g_failCount++; \
        } \
    } while (0)

// Test 1: Minimum valid control-point count is five
bool test1_MinimumControlPointCount() {
    QuarticCNUBS spline4;
    spline4.setControlPoints({{-30, 0}, {-15, 10}, {0, 0}, {15, -10}}); // 4 points
    spline4.setKnots(KnotGenerator::generateOpenUniform(4));
    TEST_ASSERT(!spline4.isValid(), "4 points must be invalid");
    auto res4 = spline4.validate();
    TEST_ASSERT(!res4.valid, "validate() must report failure for 4 points");

    QuarticCNUBS spline5;
    spline5.setControlPoints({{-40, 0}, {-20, 20}, {0, 0}, {20, -20}, {40, 0}}); // 5 points
    spline5.setKnots(KnotGenerator::generateOpenUniform(5));
    TEST_ASSERT(spline5.isValid(), "5 points with open-uniform knots must be valid");
    return true;
}

// Test 2: Knot-count formula is enforced (N + 5)
bool test2_KnotCountFormula() {
    std::vector<Vec2> pts(6, Vec2{0, 0});
    QuarticCNUBS sp;
    sp.setControlPoints(pts);

    // N = 6 points -> requires N + 5 = 11 knots
    auto knots10 = KnotGenerator::generateOpenUniform(5); // 10 knots
    sp.setKnots(knots10);
    TEST_ASSERT(!sp.isValid(), "Knot count 10 for 6 points must be invalid");

    auto knots11 = KnotGenerator::generateOpenUniform(6); // 11 knots
    sp.setKnots(knots11);
    TEST_ASSERT(sp.isValid(), "Knot count 11 for 6 points must be valid");

    auto knots12 = KnotGenerator::generateOpenUniform(7); // 12 knots
    sp.setKnots(knots12);
    TEST_ASSERT(!sp.isValid(), "Knot count 12 for 6 points must be invalid");
    return true;
}

// Test 3: Clamped curve starts exactly at the first control point
bool test3_ClampedCurveStart() {
    std::vector<Vec2> pts = {{-48.0, 12.0}, {-24.0, 36.0}, {0.0, 0.0}, {24.0, -18.0}, {48.0, 10.0}};
    QuarticCNUBS sp(pts, KnotGenerator::generateOpenUniform(5));
    Vec2 startPt = sp.evaluate(sp.domainMin());
    TEST_ASSERT(startPt.distanceTo(pts.front()) < 1e-9, "Curve start must interpolate P_0");
    return true;
}

// Test 4: Clamped curve ends exactly at the last control point
bool test4_ClampedCurveEnd() {
    std::vector<Vec2> pts = {{-48.0, 12.0}, {-24.0, 36.0}, {0.0, 0.0}, {24.0, -18.0}, {48.0, 10.0}};
    QuarticCNUBS sp(pts, KnotGenerator::generateOpenUniform(5));
    Vec2 endPt = sp.evaluate(sp.domainMax());
    TEST_ASSERT(endPt.distanceTo(pts.back()) < 1e-9, "Curve end must interpolate P_{N-1}");
    return true;
}

// Test 5: Partition of unity for the quartic basis
bool test5_PartitionOfUnity() {
    std::vector<Vec2> pts(7, Vec2{1.0, 1.0});
    QuarticCNUBS sp(pts, KnotGenerator::generateOpenUniform(7));

    for (int i = 0; i <= 20; ++i) {
        double u = sp.domainMin() + (i / 20.0) * (sp.domainMax() - sp.domainMin());
        double sum = sp.basisSum(u);
        TEST_ASSERT(std::abs(sum - 1.0) < 1e-8, "Sum of basis functions must equal 1.0 everywhere");
        Vec2 eval = sp.evaluate(u);
        TEST_ASSERT(std::abs(eval.x - 1.0) < 1e-8 && std::abs(eval.y - 1.0) < 1e-8,
                    "Evaluating curve with all P_i = (1,1) must equal (1,1)");
    }
    return true;
}

// Test 6: Moving one control point only affects its local support
bool test6_LocalSupport() {
    // 8 control points, degree 4.
    // Knots: [0, 0, 0, 0, 0, 0.25, 0.5, 0.75, 1, 1, 1, 1, 1]
    // For P_0 (index 0), support is [u_0, u_{0+5}) = [u_0, u_5) = [0.0, 0.25).
    // For any u >= 0.25 (e.g. u in [0.3, 1.0]), C(u) is completely unaffected by P_0!
    // For P_7 (index 7), support is [u_7, u_{7+5}) = [u_7, u_12) = [0.75, 1.0).
    // For any u <= 0.75 (e.g. u in [0.0, 0.7]), C(u) is completely unaffected by P_7!
    std::vector<Vec2> pts = {
        {-50, 0}, {-30, 20}, {-10, -20}, {0, 10}, {10, -10}, {25, 20}, {40, -10}, {55, 0}
    };
    auto knots = KnotGenerator::generateOpenUniform(8);
    QuarticCNUBS sp1(pts, knots);

    // Modify P_0: support ends at u_5 = 0.25
    std::vector<Vec2> ptsP0 = pts;
    ptsP0[0] = ptsP0[0] + Vec2{0.0, 50.0};
    QuarticCNUBS spP0(ptsP0, knots);

    for (double u = 0.3; u <= 1.0; u += 0.1) {
        Vec2 p1 = sp1.evaluate(u);
        Vec2 p2 = spP0.evaluate(u);
        TEST_ASSERT(p1.distanceTo(p2) < 1e-9, "Points at u >= 0.25 must be unaffected by P_0");
    }

    // Modify P_7: support starts at u_7 = 0.75
    std::vector<Vec2> ptsP7 = pts;
    ptsP7[7] = ptsP7[7] + Vec2{0.0, -50.0};
    QuarticCNUBS spP7(ptsP7, knots);

    for (double u = 0.0; u <= 0.7; u += 0.1) {
        Vec2 p1 = sp1.evaluate(u);
        Vec2 p2 = spP7.evaluate(u);
        TEST_ASSERT(p1.distanceTo(p2) < 1e-9, "Points at u <= 0.70 must be unaffected by P_7");
    }

    return true;
}

// Test 7: Non-uniform knot vectors evaluate correctly
bool test7_NonUniformKnots() {
    std::vector<Vec2> pts = {
        {-40, 0}, {-20, 20}, {0, -10}, {20, 30}, {40, 0}, {60, 20}
    };
    // Non-uniform interior knot: 0.2 instead of 0.5
    std::vector<double> nonUniformKnots = {
        0.0, 0.0, 0.0, 0.0, 0.0,
        0.2,
        1.0, 1.0, 1.0, 1.0, 1.0
    };
    QuarticCNUBS sp(pts, nonUniformKnots);
    TEST_ASSERT(sp.isValid(), "Non-uniform knot vector must be valid");

    Vec2 pStart = sp.evaluate(0.0);
    Vec2 pEnd = sp.evaluate(1.0);
    TEST_ASSERT(pStart.distanceTo(pts.front()) < 1e-9, "Non-uniform spline must start at P_0");
    TEST_ASSERT(pEnd.distanceTo(pts.back()) < 1e-9, "Non-uniform spline must end at P_N");

    Vec2 pMid = sp.evaluate(0.5);
    TEST_ASSERT(pMid.isFinite(), "Evaluated point must be finite");
    return true;
}

// Test 8: Invalid unordered knots are rejected
bool test8_UnorderedKnotsRejected() {
    std::vector<Vec2> pts(6, Vec2{0, 0});
    // Unordered interior knot: 0.7 before 0.3
    std::vector<double> badKnots = {
        0.0, 0.0, 0.0, 0.0, 0.0,
        0.7, 0.3, // Out of order!
        1.0, 1.0, 1.0, 1.0, 1.0
    };
    QuarticCNUBS sp(pts, badKnots);
    TEST_ASSERT(!sp.isValid(), "Unordered knots must be rejected");
    auto res = sp.validate();
    TEST_ASSERT(!res.valid, "Validation must fail for unordered knots");
    return true;
}

// Test 9: Invalid endpoint multiplicity is rejected
bool test9_InvalidMultiplicityRejected() {
    std::vector<Vec2> pts(5, Vec2{0, 0});
    // First endpoint multiplicity is 4 instead of 5
    std::vector<double> badStart = {
        -0.1, 0.0, 0.0, 0.0, 0.0,
        1.0, 1.0, 1.0, 1.0, 1.0
    };
    QuarticCNUBS sp1(pts, badStart);
    TEST_ASSERT(!sp1.isValid(), "Endpoint multiplicity != 5 at start must be rejected");

    // Last endpoint multiplicity is 4 instead of 5
    std::vector<double> badEnd = {
        0.0, 0.0, 0.0, 0.0, 0.0,
        1.0, 1.0, 1.0, 1.0, 1.1
    };
    QuarticCNUBS sp2(pts, badEnd);
    TEST_ASSERT(!sp2.isValid(), "Endpoint multiplicity != 5 at end must be rejected");
    return true;
}

// Test 10: 1st, 2nd, and 3rd analytic derivatives agree with finite-difference checks
bool test10_AnalyticDerivativesAgreeWithFiniteDifferences() {
    std::vector<Vec2> pts = {
        {-48, 0}, {-24, 24}, {0, 0}, {24, -24}, {48, 0}, {60, 10}
    };
    QuarticCNUBS sp(pts, KnotGenerator::generateOpenUniform(6));

    const double h = 1e-5;
    // Test inside interior spans away from boundaries
    const double testUs[] = {0.25, 0.5, 0.75};

    for (double u : testUs) {
        // First derivative test
        Vec2 analyticD1 = sp.derivative(u, 1);
        Vec2 fdD1 = (sp.evaluate(u + h) - sp.evaluate(u - h)) / (2.0 * h);
        TEST_ASSERT(analyticD1.distanceTo(fdD1) < 1e-4, "Analytic 1st derivative must match finite differences");

        // Second derivative test
        Vec2 analyticD2 = sp.derivative(u, 2);
        Vec2 fdD2 = (sp.derivative(u + h, 1) - sp.derivative(u - h, 1)) / (2.0 * h);
        TEST_ASSERT(analyticD2.distanceTo(fdD2) < 1e-3, "Analytic 2nd derivative must match finite differences");

        // Third derivative test
        Vec2 analyticD3 = sp.derivative(u, 3);
        Vec2 fdD3 = (sp.derivative(u + h, 2) - sp.derivative(u - h, 2)) / (2.0 * h);
        TEST_ASSERT(analyticD3.distanceTo(fdD3) < 0.05, "Analytic 3rd derivative must match finite differences");
    }
    return true;
}

// Test 11: Straight-line control points produce a straight curve
bool test11_StraightLineControlPoints() {
    std::vector<Vec2> pts;
    Vec2 p0{-40.0, -30.0};
    Vec2 pEnd{50.0, 40.0};
    for (int i = 0; i < 6; ++i) {
        double t = static_cast<double>(i) / 5.0;
        pts.push_back(p0 + (pEnd - p0) * t);
    }
    QuarticCNUBS sp(pts, KnotGenerator::generateOpenUniform(6));

    Vec2 lineDir = (pEnd - p0).normalized();
    for (int i = 0; i <= 20; ++i) {
        double u = i / 20.0;
        Vec2 pt = sp.evaluate(u);
        Vec2 v = pt - p0;
        double proj = v.dot(lineDir);
        Vec2 perp = v - lineDir * proj;
        TEST_ASSERT(perp.length() < 1e-8, "All points must lie exactly on the straight line");
        TEST_ASSERT(std::abs(sp.curvature(u)) < 1e-7, "Curvature along straight line must be 0");
    }
    return true;
}

// Test 12: Knot insertion preserves the curve within numerical tolerance
bool test12_KnotInsertionPreservesCurve() {
    std::vector<Vec2> pts = {
        {-48, 0}, {-24, 24}, {0, 0}, {24, -24}, {48, 0}
    };
    QuarticCNUBS original(pts, KnotGenerator::generateOpenUniform(5));
    QuarticCNUBS inserted = original;

    bool ok = inserted.insertKnot(0.35);
    TEST_ASSERT(ok, "Boehm knot insertion must succeed");
    TEST_ASSERT(inserted.pointCount() == 6, "Inserted curve must have N+1 = 6 control points");
    TEST_ASSERT(inserted.knotCount() == 11, "Inserted curve must have M+1 = 11 knots");

    // Compare points along curve
    for (int i = 0; i <= 100; ++i) {
        double u = i / 100.0;
        Vec2 pOrig = original.evaluate(u);
        Vec2 pIns = inserted.evaluate(u);
        TEST_ASSERT(pOrig.distanceTo(pIns) < 1e-9, "Boehm knot insertion must preserve exact curve geometry");
    }
    return true;
}

// Test 13: Parameter sampling returns S + 1 points
bool test13_ParameterSamplingCount() {
    QuarticCNUBS sp;
    const int intervals = 37;
    auto samples = sp.sampleByParameter(intervals);
    TEST_ASSERT(static_cast<int>(samples.size()) == intervals + 1, "Parameter sampling must return exactly S + 1 points");
    TEST_ASSERT(samples.front().index == 0, "First sample index must be 0");
    TEST_ASSERT(samples.back().index == intervals, "Last sample index must be S");
    return true;
}

// Test 14: Arc-length sampling includes both exact endpoints
bool test14_ArcLengthSamplingEndpoints() {
    QuarticCNUBS sp;
    const int intervals = 50;
    auto samples = sp.sampleByArcLength(intervals);
    TEST_ASSERT(static_cast<int>(samples.size()) == intervals + 1, "Arc-length sampling must return S + 1 points");
    TEST_ASSERT(samples.front().position.distanceTo(sp.controlPoints().front()) < 1e-9, "Arc-length start must match P_0");
    TEST_ASSERT(samples.back().position.distanceTo(sp.controlPoints().back()) < 1e-9, "Arc-length end must match P_{N-1}");
    return true;
}

// Test 15: Save/load round-trip preserves project data
bool test15_SaveLoadRoundTrip() {
    SplineDocument doc;
    doc.setProjectName("Autonomous Route Alpha");
    doc.addSpline("Side Auto");

    std::string jsonStr = ProjectSerializer::serializeToJson(doc);
    TEST_ASSERT(!jsonStr.empty(), "Serialized JSON must not be empty");

    SplineDocument loadedDoc;
    std::string err;
    bool ok = ProjectSerializer::deserializeFromJson(jsonStr, loadedDoc, err);
    TEST_ASSERT(ok, "Deserialization must succeed");
    TEST_ASSERT(loadedDoc.projectName() == "Autonomous Route Alpha", "Project name must match");
    TEST_ASSERT(loadedDoc.splines().size() == doc.splines().size(), "Spline count must match");

    const auto& origPts = doc.splines()[0].spline.controlPoints();
    const auto& loadPts = loadedDoc.splines()[0].spline.controlPoints();
    TEST_ASSERT(origPts.size() == loadPts.size(), "Point counts must match");
    for (size_t i = 0; i < origPts.size(); ++i) {
        TEST_ASSERT(origPts[i].distanceTo(loadPts[i]) < 1e-9, "Control point coordinates must match");
    }
    return true;
}

// Test 16: CSV, JSON, and C++ exports contain the expected sample count
bool test16_ExportsSampleCount() {
    QuarticCNUBS sp;
    ExportOptions opt;
    opt.intervals = 25; // 25 intervals -> 26 samples

    // CSV
    opt.format = ExportFormat::CSV;
    std::string csv = ExportService::exportSpline("TestPath", sp, opt);
    // Count newlines in CSV (1 header + 26 sample rows = 27 rows)
    int csvRows = 0;
    for (char c : csv) if (c == '\n') csvRows++;
    TEST_ASSERT(csvRows == 27, "CSV must contain 1 header + 26 sample rows");

    // JSON
    opt.format = ExportFormat::JSON;
    std::string json = ExportService::exportSpline("TestPath", sp, opt);
    TEST_ASSERT(json.find("\"sampleCount\": 26") != std::string::npos, "JSON must report sampleCount: 26");

    // C++
    opt.format = ExportFormat::CppHeader;
    std::string cpp = ExportService::exportSpline("TestPath", sp, opt);
    TEST_ASSERT(cpp.find("SampleCount = 26;") != std::string::npos, "C++ header must define SampleCount = 26");
    return true;
}

// Test 17: Field-to-screen and screen-to-field transformations are inverses within tolerance
bool test17_TransformInverses() {
    const Vec2 testPoints[] = {
        {0.0, 0.0}, {72.0, 72.0}, {-72.0, -72.0}, {24.5, -48.2}, {-60.1, 33.7}
    };
    for (const auto& pt : testPoints) {
        Vec2 scene = FieldTransform::fieldToScene(pt);
        Vec2 back = FieldTransform::sceneToField(scene);
        TEST_ASSERT(pt.distanceTo(back) < 1e-12, "sceneToField(fieldToScene(pt)) must invert exactly");
    }
    return true;
}

// Test 18: The top-right field corner maps to (+72, +72)
bool test18_TopRightFieldCorner() {
    Vec2 topRightField{72.0, 72.0};
    Vec2 scenePt = FieldTransform::fieldToScene(topRightField);
    // In scene coordinates (+y downwards): y_scene = -72
    TEST_ASSERT(scenePt.x == 72.0 && scenePt.y == -72.0, "Top-right field corner (+72, +72) must map to scene (72, -72)");
    Vec2 recovered = FieldTransform::sceneToField(scenePt);
    TEST_ASSERT(recovered == topRightField, "Recovered field point must equal (+72, +72)");
    return true;
}

// Test 19: The bottom-left field corner maps to (-72, -72)
bool test19_BottomLeftFieldCorner() {
    Vec2 bottomLeftField{-72.0, -72.0};
    Vec2 scenePt = FieldTransform::fieldToScene(bottomLeftField);
    // In scene coordinates (+y downwards): y_scene = +72
    TEST_ASSERT(scenePt.x == -72.0 && scenePt.y == 72.0, "Bottom-left field corner (-72, -72) must map to scene (-72, 72)");
    Vec2 recovered = FieldTransform::sceneToField(scenePt);
    TEST_ASSERT(recovered == bottomLeftField, "Recovered field point must equal (-72, -72)");
    return true;
}

int main() {
    std::cout << "=========================================================\n";
    std::cout << "        CNUBS Path Editor - Automated Test Suite         \n";
    std::cout << "=========================================================\n\n";

    RUN_TEST(test1_MinimumControlPointCount, "Test 1: Minimum valid control-point count is five");
    RUN_TEST(test2_KnotCountFormula, "Test 2: Knot-count formula is enforced (N + 5)");
    RUN_TEST(test3_ClampedCurveStart, "Test 3: Clamped curve starts exactly at first control point");
    RUN_TEST(test4_ClampedCurveEnd, "Test 4: Clamped curve ends exactly at last control point");
    RUN_TEST(test5_PartitionOfUnity, "Test 5: Partition of unity for the quartic basis");
    RUN_TEST(test6_LocalSupport, "Test 6: Moving one control point only affects its local support");
    RUN_TEST(test7_NonUniformKnots, "Test 7: Non-uniform knot vectors evaluate correctly");
    RUN_TEST(test8_UnorderedKnotsRejected, "Test 8: Invalid unordered knots are rejected");
    RUN_TEST(test9_InvalidMultiplicityRejected, "Test 9: Invalid endpoint multiplicity is rejected");
    RUN_TEST(test10_AnalyticDerivativesAgreeWithFiniteDifferences, "Test 10: 1st, 2nd, 3rd derivatives match finite differences");
    RUN_TEST(test11_StraightLineControlPoints, "Test 11: Straight-line control points produce straight curve");
    RUN_TEST(test12_KnotInsertionPreservesCurve, "Test 12: Knot insertion preserves curve within tolerance");
    RUN_TEST(test13_ParameterSamplingCount, "Test 13: Parameter sampling returns S + 1 points");
    RUN_TEST(test14_ArcLengthSamplingEndpoints, "Test 14: Arc-length sampling includes both exact endpoints");
    RUN_TEST(test15_SaveLoadRoundTrip, "Test 15: Save/load round-trip preserves project data");
    RUN_TEST(test16_ExportsSampleCount, "Test 16: CSV, JSON, C++ exports contain expected sample count");
    RUN_TEST(test17_TransformInverses, "Test 17: Field-to-screen and screen-to-field are inverses");
    RUN_TEST(test18_TopRightFieldCorner, "Test 18: Top-right field corner maps to (+72, +72)");
    RUN_TEST(test19_BottomLeftFieldCorner, "Test 19: Bottom-left field corner maps to (-72, -72)");

    std::cout << "\n=========================================================\n";
    std::cout << "Summary: " << g_passCount << " passed, " << g_failCount << " failed.\n";
    std::cout << "=========================================================\n";

    return (g_failCount == 0) ? 0 : 1;
}
