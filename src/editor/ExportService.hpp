#pragma once

#include "editor/motion/QuarticCNUBS.hpp"
#include "editor/motion/HeadingProfile.hpp"
#include <string>
#include <vector>

namespace cnubs {

enum class ExportFormat {
    CSV,
    JSON,
    CppHeader
};

enum class SamplingMode {
    ArcLength,
    Parameter
};

struct ExportOptions {
    ExportFormat format{ExportFormat::CSV};
    SamplingMode samplingMode{SamplingMode::ArcLength};
    int intervals{50};                     // S intervals -> S + 1 samples
    int precision{4};                       // Decimal places
    bool includeDerivatives{true};
    bool includeTangents{true};
    bool includeHeading{true};
    bool includeCurvature{true};
    bool includeArcLength{true};
    std::string customCppNamespace{"RobotPath"};
};

class ExportService {
public:
    /**
     * @brief Generates exported string in the chosen format.
     */
    static std::string exportSpline(
        const std::string& splineName,
        const QuarticCNUBS& spline,
        const ExportOptions& options,
        const HeadingPlan* headingPlan = nullptr
    );

    static std::string toCSV(
        const std::vector<CNUBSSample>& samples,
        const ExportOptions& options
    );

    static std::string toJSON(
        const std::string& splineName,
        const std::vector<CNUBSSample>& samples,
        const ExportOptions& options
    );

    static std::string toCppHeader(
        const std::string& splineName,
        const std::vector<CNUBSSample>& samples,
        const ExportOptions& options
    );
};

} // namespace cnubs
