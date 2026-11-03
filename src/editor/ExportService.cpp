#include "editor/ExportService.hpp"
#include <sstream>
#include <iomanip>
#include <cctype>
#include <stdexcept>
#include <numbers>

namespace cnubs {

static std::string sanitizeIdentifier(const std::string& input) {
    std::string res;
    for (char c : input) {
        if (std::isalnum(static_cast<unsigned char>(c))) {
            res += c;
        } else {
            res += '_';
        }
    }
    if (res.empty() || std::isdigit(static_cast<unsigned char>(res[0]))) {
        res = "Path_" + res;
    }
    return res;
}

std::string ExportService::exportSpline(
    const std::string& splineName,
    const QuarticCNUBS& spline,
    const ExportOptions& options,
    const HeadingPlan* headingPlan
) {
    std::vector<CNUBSSample> samples;
    if (options.samplingMode == SamplingMode::ArcLength) {
        samples = spline.sampleByArcLength(options.intervals);
    } else {
        samples = spline.sampleByParameter(options.intervals);
    }

    if (headingPlan && options.includeHeading) {
        const HeadingProfile profile(spline, *headingPlan);
        if (!profile.valid()) throw std::invalid_argument(profile.error());
        for (auto& sample : samples) {
            sample.headingRad = profile.evaluate(sample.u).angle;
            sample.headingDeg = sample.headingRad * 180.0 / std::numbers::pi;
        }
    }

    switch (options.format) {
        case ExportFormat::CSV:
            return toCSV(samples, options);
        case ExportFormat::JSON:
            return toJSON(splineName, samples, options);
        case ExportFormat::CppHeader:
            return toCppHeader(splineName, samples, options);
    }
    return "";
}

std::string ExportService::toCSV(
    const std::vector<CNUBSSample>& samples,
    const ExportOptions& options
) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(options.precision);

    // CSV Header
    ss << "sample_index,u,x_inches,y_inches";
    if (options.includeArcLength) ss << ",cumulative_arc_length_inches";
    if (options.includeDerivatives) ss << ",dx_du,dy_du,d2x_du2,d2y_du2,d3x_du3,d3y_du3";
    if (options.includeTangents) ss << ",tangent_x,tangent_y";
    if (options.includeHeading) ss << ",heading_degrees";
    if (options.includeCurvature) ss << ",curvature_per_inch";
    ss << "\n";

    // Rows
    for (const auto& s : samples) {
        ss << s.index << "," << s.u << "," << s.position.x << "," << s.position.y;
        if (options.includeArcLength) ss << "," << s.cumulativeArcLength;
        if (options.includeDerivatives) {
            ss << "," << s.velocity.x << "," << s.velocity.y
               << "," << s.acceleration.x << "," << s.acceleration.y
               << "," << s.jerk.x << "," << s.jerk.y;
        }
        if (options.includeTangents) ss << "," << s.unitTangent.x << "," << s.unitTangent.y;
        if (options.includeHeading) ss << "," << s.headingDeg;
        if (options.includeCurvature) ss << "," << s.curvature;
        ss << "\n";
    }

    return ss.str();
}

std::string ExportService::toJSON(
    const std::string& splineName,
    const std::vector<CNUBSSample>& samples,
    const ExportOptions& options
) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(options.precision);

    ss << "{\n";
    ss << "  \"splineName\": \"" << splineName << "\",\n";
    ss << "  \"samplingMethod\": \"" << (options.samplingMode == SamplingMode::ArcLength ? "ArcLength" : "Parameter") << "\",\n";
    ss << "  \"intervalCount\": " << options.intervals << ",\n";
    ss << "  \"sampleCount\": " << samples.size() << ",\n";
    ss << "  \"samples\": [\n";

    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        ss << "    {\n";
        ss << "      \"index\": " << s.index << ",\n";
        ss << "      \"u\": " << s.u << ",\n";
        ss << "      \"x\": " << s.position.x << ",\n";
        ss << "      \"y\": " << s.position.y;

        if (options.includeArcLength) {
            ss << ",\n      \"arcLength\": " << s.cumulativeArcLength;
        }
        if (options.includeDerivatives) {
            ss << ",\n      \"dx_du\": " << s.velocity.x
               << ",\n      \"dy_du\": " << s.velocity.y
               << ",\n      \"d2x_du2\": " << s.acceleration.x
               << ",\n      \"d2y_du2\": " << s.acceleration.y
               << ",\n      \"d3x_du3\": " << s.jerk.x
               << ",\n      \"d3y_du3\": " << s.jerk.y;
        }
        if (options.includeTangents) {
            ss << ",\n      \"tangentX\": " << s.unitTangent.x
               << ",\n      \"tangentY\": " << s.unitTangent.y;
        }
        if (options.includeHeading) {
            ss << ",\n      \"headingDeg\": " << s.headingDeg;
        }
        if (options.includeCurvature) {
            ss << ",\n      \"curvature\": " << s.curvature;
        }
        ss << "\n    }";
        if (i + 1 < samples.size()) ss << ",";
        ss << "\n";
    }

    ss << "  ]\n";
    ss << "}\n";

    return ss.str();
}

std::string ExportService::toCppHeader(
    const std::string& splineName,
    const std::vector<CNUBSSample>& samples,
    const ExportOptions& options
) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(options.precision);

    std::string safeName = sanitizeIdentifier(splineName);
    std::string ns = options.customCppNamespace.empty() ? "RobotPath" : options.customCppNamespace;

    ss << "// Generated by CNUBS Path Editor for X-Drive Holonomic Robot\n";
    ss << "// Spline: " << splineName << "\n";
    ss << "// Sample Count: " << samples.size() << " (" << options.intervals << " intervals)\n";
    ss << "#pragma once\n\n";
    ss << "#include <array>\n";
    ss << "#include <cstddef>\n\n";
    ss << "namespace " << ns << " {\n\n";

    ss << "struct PathPoint {\n";
    ss << "    double u;\n";
    ss << "    double x;\n";
    ss << "    double y;\n";
    if (options.includeArcLength)   ss << "    double arc_length;\n";
    if (options.includeHeading)     ss << "    double heading_deg;\n";
    if (options.includeCurvature)   ss << "    double curvature;\n";
    if (options.includeTangents)    ss << "    double tangent_x;\n    double tangent_y;\n";
    if (options.includeDerivatives) ss << "    double dx_du;\n    double dy_du;\n";
    ss << "};\n\n";

    ss << "inline constexpr std::size_t " << safeName << "_SampleCount = " << samples.size() << ";\n\n";
    ss << "inline constexpr std::array<PathPoint, " << safeName << "_SampleCount> " << safeName << " = {{\n";

    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        ss << "    {" << s.u << ", " << s.position.x << ", " << s.position.y;
        if (options.includeArcLength)   ss << ", " << s.cumulativeArcLength;
        if (options.includeHeading)     ss << ", " << s.headingDeg;
        if (options.includeCurvature)   ss << ", " << s.curvature;
        if (options.includeTangents)    ss << ", " << s.unitTangent.x << ", " << s.unitTangent.y;
        if (options.includeDerivatives) ss << ", " << s.velocity.x << ", " << s.velocity.y;
        ss << "}";
        if (i + 1 < samples.size()) ss << ",";
        ss << "\n";
    }

    ss << "}};\n\n";
    ss << "} // namespace " << ns << "\n";

    return ss.str();
}

} // namespace cnubs
