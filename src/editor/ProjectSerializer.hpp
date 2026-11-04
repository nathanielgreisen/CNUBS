#pragma once

#include "editor/SplineDocument.hpp"
#include <string>

namespace cnubs {

class ProjectSerializer {
public:
    static constexpr const char* CurrentFormatVersion = "1.1.0";

    /**
     * @brief Serializes a SplineDocument into a formatted JSON string.
     */
    static std::string serializeToJson(const SplineDocument& doc);

    /**
     * @brief Deserializes a JSON string into a SplineDocument.
     * @param jsonStr Raw JSON input.
     * @param doc Output document to populate.
     * @param errorMsg Output error message on failure.
     * @return true on success, false on error.
     */
    static bool deserializeFromJson(const std::string& jsonStr, SplineDocument& doc, std::string& errorMsg);

    /**
     * @brief Saves document to file at filePath.
     */
    static bool saveToFile(const std::string& filePath, const SplineDocument& doc, std::string& errorMsg);

    /**
     * @brief Loads document from file at filePath.
     */
    static bool loadFromFile(const std::string& filePath, SplineDocument& doc, std::string& errorMsg);
};

} // namespace cnubs
