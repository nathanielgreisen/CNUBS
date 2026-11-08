#include "editor/motion/HeadingProfile.hpp"
#include "editor/SplineDocument.hpp"
#include "editor/ProjectSerializer.hpp"
#include "editor/ExportService.hpp"
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace cnubs;
namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
void close(double a, double b, double tolerance, const char* message) {
    if (std::abs(a-b) > tolerance) {
        std::cerr << a << " != " << b << '\n';
        throw std::runtime_error(message);
    }
}
constexpr double Deg = std::numbers::pi / 180.0;
QuarticCNUBS line() {
    return QuarticCNUBS({{0,0}, {25,0}, {50,0}, {75,0}, {100,0}},
                        KnotGenerator::generateOpenUniform(5));
}
void persistenceAndExports() {
    SplineDocument doc;
    auto& sp = *doc.activeSpline();
    sp.path.headingPlan.initialHeadingDeg = 25;
    sp.path.headingPlan.sections = {{.2, HeadingMode::Constant}, {.4, HeadingMode::Linear, 125},
                              {.7, HeadingMode::Tangent, 0, {}, 22}, {1, HeadingMode::Lock, 0, {68,62}}};
    const auto json = ProjectSerializer::serializeToJson(doc);
    SplineDocument loaded;
    std::string error;
    require(ProjectSerializer::deserializeFromJson(json, loaded, error), "New project round-trip");
    require(loaded.activeSpline()->path.headingPlan.sections.size() == 4, "All heading sections persist");
    close(loaded.activeSpline()->path.headingPlan.sections[2].tangentOffsetDeg, 22, 1e-12, "Tangent offset persists");
    const HeadingProfile original(sp.path.spline, sp.path.headingPlan);
    const auto& copy = *loaded.activeSpline();
    const HeadingProfile restored(copy.path.spline, copy.path.headingPlan);
    require(original.valid() && restored.valid(), "Restored profile valid");
    for (int i = 0; i <= 100; ++i)
        close(original.evaluate(i/100.0).angle, restored.evaluate(i/100.0).angle, 1e-12, "Saved headings agree");
    std::string legacy = json;
    const auto begin = legacy.find("      \"headingPlan\":");
    const auto end = legacy.find("      \"displayOptions\":", begin);
    legacy.erase(begin, end-begin);
    require(ProjectSerializer::deserializeFromJson(legacy, loaded, error), "Legacy project loads");
    require(loaded.activeSpline()->path.headingPlan.sections.front().mode == HeadingMode::Tangent, "Legacy tangent default");
    std::string bad = json;
    bad.replace(bad.find("\"constant\""), 10, "\"mystery\"");
    const auto before = ProjectSerializer::serializeToJson(loaded);
    require(!ProjectSerializer::deserializeFromJson(bad, loaded, error), "Unknown mode rejected");
    require(ProjectSerializer::serializeToJson(loaded) == before, "Failed load leaves document intact");

    HeadingPlan constant;
    constant.initialHeadingDeg = 75;
    constant.sections.front().mode = HeadingMode::Constant;
    ExportOptions options;
    options.intervals = 2;
    options.includeArcLength = options.includeDerivatives = options.includeTangents = options.includeCurvature = false;
    for (auto sampling : {SamplingMode::Parameter, SamplingMode::ArcLength}) {
        options.samplingMode = sampling;
        options.format = ExportFormat::CSV;
        const auto csv = ExportService::exportSpline("Test", line(), options, &constant);
        require(csv.find(",75.0000\n") != std::string::npos, "CSV uses robot heading");
        options.format = ExportFormat::JSON;
        require(ExportService::exportSpline("Test", line(), options, &constant).find("\"headingDeg\": 75.0000") != std::string::npos, "JSON uses robot heading");
        options.format = ExportFormat::CppHeader;
        require(ExportService::exportSpline("Test", line(), options, &constant).find(", 75.0000}") != std::string::npos, "C++ uses robot heading");
    }
    constant.sections.front() = {1, HeadingMode::Lock, 0, {50,0}};
    bool rejected = false;
    try { (void)ExportService::exportSpline("Test", line(), options, &constant); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Invalid heading cannot silently export");
}
}
int main() {
    try {
        persistenceAndExports();
        std::cout << "Heading persistence and exports passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
}
