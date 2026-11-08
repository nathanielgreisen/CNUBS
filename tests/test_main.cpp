#include <iostream>
#include <vector>
#include <cmath>
#include <string>
#include <sstream>
#include <cassert>

#include "editor/motion/Vec2.hpp"
#include "editor/motion/QuarticCNUBS.hpp"
#include "editor/motion/KnotGenerator.hpp"
#include "editor/motion/ArcLengthTable.hpp"
#include "editor/SplineDocument.hpp"
#include "editor/ProjectSerializer.hpp"
#include "editor/ExportService.hpp"
#include "editor/FieldTransform.hpp"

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

    const auto& origPts = doc.splines()[0].path.spline.controlPoints();
    const auto& loadPts = loadedDoc.splines()[0].path.spline.controlPoints();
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
