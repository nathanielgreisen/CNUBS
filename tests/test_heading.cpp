#include "HeadingProfile.hpp"
#include "SplineDocument.hpp"
#include "ProjectSerializer.hpp"
#include "ExportService.hpp"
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
void modesAndDerivatives() {
    const auto spline = line();
    HeadingPlan plan;
    plan.initialHeadingDeg = 90;
    plan.sections = {{1, HeadingMode::Constant}};
    HeadingProfile constant(spline, plan);
    require(constant.valid(), "Constant should be valid");
    close(constant.evaluate(0.4).angle, 90*Deg, 1e-12, "Constant heading");
    close(constant.evaluate(0.4).first, 0, 1e-12, "Constant derivative");
    plan.sections = {{1, HeadingMode::Tangent}};
    HeadingProfile tangent(spline, plan);
    require(tangent.valid(), "Tangent should be valid");
    close(tangent.evaluate(.4).angle, 0, 1e-12, "Straight tangent");
    plan.initialHeadingDeg = 170;
    plan.sections = {{1, HeadingMode::Linear, -170}};
    HeadingProfile linear(spline, plan);
    require(linear.valid(), "Linear should be valid");
    close(linear.evaluate(0).angle, 170*Deg, 1e-12, "Linear start");
    close(linear.evaluate(.5).angle, 180*Deg, 1e-12, "Linear takes short turn across wrap");
    close(linear.evaluate(1).angle, 190*Deg, 1e-12, "Unwrapped linear end");
    close(linear.evaluate(1).first, 20*Deg, 1e-10, "Linear heading has constant slope");
    close(linear.evaluate(1).second, 0, 1e-10, "Linear heading has zero second derivative");
    close(linear.evaluate(.25).angle, 175*Deg, 1e-10, "Linear heading interpolates directly in u");
    plan.sections = {{1, HeadingMode::Tangent, 0, {}, 30}};
    close(HeadingProfile(spline, plan).evaluate(.4).angle, 30*Deg, 1e-12, "Tangent offset");
    plan.sections = {{1, HeadingMode::Lock, 0, {50,25}}};
    HeadingProfile target(spline, plan);
    require(target.valid(), "Off-path target should be valid");
    close(target.evaluate(.5).angle, 90*Deg, 1e-12, "Target heading");
    close(target.evaluate(.5).first, 4, 1e-12, "Target angular derivative");
    for (double u : {.15, .37, .8}) {
        const double h = 1e-5;
        const auto mid = target.evaluate(u), a = target.evaluate(u-h), b = target.evaluate(u+h);
        close(mid.first, (b.angle-a.angle)/(2*h), 1e-7, "Analytic first derivative");
        close(mid.second, (b.first-a.first)/(2*h), 1e-6, "Analytic second derivative");
    }
}
void allTransitions() {
    QuarticCNUBS spline;
    for (auto a : {HeadingMode::Constant, HeadingMode::Tangent, HeadingMode::Linear, HeadingMode::Lock}) {
        for (auto b : {HeadingMode::Constant, HeadingMode::Tangent, HeadingMode::Linear, HeadingMode::Lock}) {
            HeadingPlan plan;
            plan.initialHeadingDeg = -130;
            plan.sections = {{.43, a, 165, {65,65}}, {1, b, -100, {-65,65}}};
            const HeadingProfile profile(spline, plan);
            require(profile.valid(), profile.error().c_str());
            for (double boundary : {.43, HeadingProfile::entryBlendEnd(.43,1)}) {
                const double eps = 1e-9;
                const auto left = profile.evaluate(boundary-eps), right = profile.evaluate(boundary+eps);
                close(left.angle, right.angle, 1e-5, "Section angle continuity");
                if (b == HeadingMode::Tangent || b == HeadingMode::Lock) {
                    close(left.first, right.first, 1e-3, "Blended section first derivative continuity");
                    close(left.second, right.second, .1, "Blended section second derivative continuity");
                }
            }
            const double u = .45, h = 1e-6;
            const auto v = profile.evaluate(u), before = profile.evaluate(u-h), after = profile.evaluate(u+h);
            close(v.first, (after.angle-before.angle)/(2*h), 1e-4, "Blend derivative");
            close(v.second, (after.first-before.first)/(2*h), .01, "Blend second derivative");
            for (int i = 0; i <= 1000; ++i)
                require(std::isfinite(profile.evaluate(i/1000.0).angle), "Finite heading across every transition");
        }
    }
    HeadingPlan plan;
    plan.sections = {{.4, HeadingMode::Linear, 90}, {.4002, HeadingMode::Tangent},
                     {.8, HeadingMode::Constant}, {1, HeadingMode::Linear, -90}};
    const HeadingProfile profile(spline, plan);
    require(profile.valid(), "Very short sections remain continuous");
    close(profile.evaluate(.8).angle, profile.evaluate(.4002).angle, 1e-9, "Constant inherits ending heading");
    close(profile.evaluate(.41).first, 0, 1e-12, "Constant never rotates during entry");
    require(!profile.requiredStops().empty(), "Heading rate changes carry stop requirements for future timing");
    close(std::remainder(profile.evaluate(1).angle + 90*Deg, 2*std::numbers::pi), 0, 1e-9, "Final linear heading is reached");
}
void windingAndSingularities() {
    QuarticCNUBS loop({{1,0}, {1,2}, {-3,0}, {1,-2}, {1,0}}, KnotGenerator::generateOpenUniform(5));
    HeadingPlan plan;
    plan.sections = {{1, HeadingMode::Lock, 0, {0,0}}};
    HeadingProfile profile(loop, plan);
    require(profile.valid(), "Looping lock heading should be valid");
    close(profile.evaluate(1).angle-profile.evaluate(0).angle, 2*std::numbers::pi, 1e-9, "Full target winding preserved");
    double previous = profile.evaluate(0).angle;
    for (int i = 1; i <= 1000; ++i) {
        const double angle = profile.evaluate(i/1000.0).angle;
        require(std::abs(angle-previous) < .1, "No atan2 branch jumps");
        previous = angle;
    }
    // Evaluation order cannot affect unwrapping (scrubbing backward / random access).
    close(profile.evaluate(.82).angle, HeadingProfile(loop, plan).evaluate(.82).angle, 1e-12, "Stateless heading evaluation");
    plan.sections.front().target = {37.123456789,0};
    require(!HeadingProfile(line(), plan).valid(), "Off-grid target crossing must be rejected");
    plan.sections = {{1, HeadingMode::Tangent}};
    QuarticCNUBS stopped(std::vector<Vec2>(5, {1,1}), KnotGenerator::generateOpenUniform(5));
    require(!HeadingProfile(stopped, plan).valid(), "Zero tangent must be rejected");
    plan.sections.front().mode = HeadingMode::Constant;
    require(HeadingProfile(stopped, plan).valid(), "Constant heading is defined on stationary geometry");
    plan.sections.front().endU = .8;
    require(!HeadingProfile(line(), plan).valid(), "Uncovered domain must be rejected");
}
void persistenceAndExports() {
    SplineDocument doc;
    auto& sp = *doc.activeSpline();
    sp.headingPlan.initialHeadingDeg = 25;
    sp.headingPlan.sections = {{.2, HeadingMode::Constant}, {.4, HeadingMode::Linear, 125},
                              {.7, HeadingMode::Tangent, 0, {}, 22}, {1, HeadingMode::Lock, 0, {68,62}}};
    const auto json = ProjectSerializer::serializeToJson(doc);
    SplineDocument loaded;
    std::string error;
    require(ProjectSerializer::deserializeFromJson(json, loaded, error), "New project round-trip");
    require(loaded.activeSpline()->headingPlan.sections.size() == 4, "All heading sections persist");
    close(loaded.activeSpline()->headingPlan.sections[2].tangentOffsetDeg, 22, 1e-12, "Tangent offset persists");
    const HeadingProfile original(sp.spline, sp.headingPlan);
    const auto& copy = *loaded.activeSpline();
    const HeadingProfile restored(copy.spline, copy.headingPlan);
    require(original.valid() && restored.valid(), "Restored profile valid");
    for (int i = 0; i <= 100; ++i)
        close(original.evaluate(i/100.0).angle, restored.evaluate(i/100.0).angle, 1e-12, "Saved headings agree");
    std::string legacy = json;
    const auto begin = legacy.find("      \"headingPlan\":");
    const auto end = legacy.find("      \"displayOptions\":", begin);
    legacy.erase(begin, end-begin);
    require(ProjectSerializer::deserializeFromJson(legacy, loaded, error), "Legacy project loads");
    require(loaded.activeSpline()->headingPlan.sections.front().mode == HeadingMode::Tangent, "Legacy tangent default");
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
        modesAndDerivatives();
        allTransitions();
        windingAndSingularities();
        persistenceAndExports();
        std::cout << "Heading modes, 16 transitions, derivatives, winding, singularities, persistence and exports passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
}
