#include "editor/ProjectSerializer.hpp"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cctype>
#include <map>
#include <variant>
#include <filesystem>
#include <limits>

namespace cnubs {

// Lightweight internal JSON parser
namespace json {

struct Value;
using Object = std::map<std::string, Value>;
using Array = std::vector<Value>;

struct Value {
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> data{nullptr};

    [[nodiscard]] bool isNull() const { return std::holds_alternative<std::nullptr_t>(data); }
    [[nodiscard]] bool isBool() const { return std::holds_alternative<bool>(data); }
    [[nodiscard]] bool isNumber() const { return std::holds_alternative<double>(data); }
    [[nodiscard]] bool isString() const { return std::holds_alternative<std::string>(data); }
    [[nodiscard]] bool isArray() const { return std::holds_alternative<Array>(data); }
    [[nodiscard]] bool isObject() const { return std::holds_alternative<Object>(data); }

    [[nodiscard]] bool asBool(bool def = false) const {
        return isBool() ? std::get<bool>(data) : def;
    }
    [[nodiscard]] double asDouble(double def = 0.0) const {
        return isNumber() ? std::get<double>(data) : def;
    }
    [[nodiscard]] const std::string& asString(const std::string& def = "") const {
        static const std::string empty;
        return isString() ? std::get<std::string>(data) : (def.empty() ? empty : def);
    }
    [[nodiscard]] const Array& asArray() const {
        static const Array empty;
        return isArray() ? std::get<Array>(data) : empty;
    }
    [[nodiscard]] const Object& asObject() const {
        static const Object empty;
        return isObject() ? std::get<Object>(data) : empty;
    }

    [[nodiscard]] bool hasKey(const std::string& key) const {
        if (!isObject()) return false;
        const auto& obj = std::get<Object>(data);
        return obj.find(key) != obj.end();
    }
    [[nodiscard]] const Value& operator[](const std::string& key) const {
        static const Value nullVal;
        if (!isObject()) return nullVal;
        const auto& obj = std::get<Object>(data);
        auto it = obj.find(key);
        return (it != obj.end()) ? it->second : nullVal;
    }
};

class Parser {
public:
    explicit Parser(std::string_view src) : m_src(src) {}

    bool parse(Value& out, std::string& err) {
        skipWhitespace();
        if (m_pos >= m_src.size()) {
            err = "Empty JSON input";
            return false;
        }
        if (!parseValue(out, err)) {
            return false;
        }
        skipWhitespace();
        if (m_pos < m_src.size()) {
            err = "Unexpected trailing characters after JSON";
            return false;
        }
        return true;
    }

private:
    std::string_view m_src;
    size_t m_pos{0};

    void skipWhitespace() {
        while (m_pos < m_src.size() && (std::isspace(static_cast<unsigned char>(m_src[m_pos])) != 0)) {
            m_pos++;
        }
    }

    bool parseValue(Value& val, std::string& err) {
        skipWhitespace();
        if (m_pos >= m_src.size()) {
            err = "Unexpected end of input while parsing value";
            return false;
        }

        char c = m_src[m_pos];
        if (c == '{') return parseObject(val, err);
        if (c == '[') return parseArray(val, err);
        if (c == '"') return parseString(val, err);
        if (c == 't' || c == 'f') return parseBool(val, err);
        if (c == 'n') return parseNull(val, err);
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c)) != 0) return parseNumber(val, err);

        err = std::string("Unexpected token '") + c + "' at position " + std::to_string(m_pos);
        return false;
    }

    bool parseObject(Value& val, std::string& err) {
        m_pos++; // skip '{'
        Object obj;
        skipWhitespace();
        if (m_pos < m_src.size() && m_src[m_pos] == '}') {
            m_pos++;
            val.data = std::move(obj);
            return true;
        }

        while (m_pos < m_src.size()) {
            skipWhitespace();
            if (m_pos >= m_src.size() || m_src[m_pos] != '"') {
                err = "Expected string key in object";
                return false;
            }
            Value keyVal;
            if (!parseString(keyVal, err)) return false;
            std::string key = keyVal.asString();

            skipWhitespace();
            if (m_pos >= m_src.size() || m_src[m_pos] != ':') {
                err = "Expected ':' after key in object";
                return false;
            }
            m_pos++; // skip ':'

            Value memberVal;
            if (!parseValue(memberVal, err)) return false;
            obj[std::move(key)] = std::move(memberVal);

            skipWhitespace();
            if (m_pos < m_src.size() && m_src[m_pos] == ',') {
                m_pos++;
                continue;
            }
            if (m_pos < m_src.size() && m_src[m_pos] == '}') {
                m_pos++;
                val.data = std::move(obj);
                return true;
            }
            err = "Expected ',' or '}' in object";
            return false;
        }
        err = "Unterminated object";
        return false;
    }

    bool parseArray(Value& val, std::string& err) {
        m_pos++; // skip '['
        Array arr;
        skipWhitespace();
        if (m_pos < m_src.size() && m_src[m_pos] == ']') {
            m_pos++;
            val.data = std::move(arr);
            return true;
        }

        while (m_pos < m_src.size()) {
            Value element;
            if (!parseValue(element, err)) return false;
            arr.push_back(std::move(element));

            skipWhitespace();
            if (m_pos < m_src.size() && m_src[m_pos] == ',') {
                m_pos++;
                continue;
            }
            if (m_pos < m_src.size() && m_src[m_pos] == ']') {
                m_pos++;
                val.data = std::move(arr);
                return true;
            }
            err = "Expected ',' or ']' in array";
            return false;
        }
        err = "Unterminated array";
        return false;
    }

    bool parseString(Value& val, std::string& err) {
        m_pos++; // skip opening '"'
        std::string s;
        while (m_pos < m_src.size()) {
            char c = m_src[m_pos++];
            if (c == '"') {
                val.data = std::move(s);
                return true;
            }
            if (c == '\\') {
                if (m_pos >= m_src.size()) {
                    err = "Incomplete escape sequence";
                    return false;
                }
                char esc = m_src[m_pos++];
                if (esc == '"') s += '"';
                else if (esc == '\\') s += '\\';
                else if (esc == '/') s += '/';
                else if (esc == 'b') s += '\b';
                else if (esc == 'f') s += '\f';
                else if (esc == 'n') s += '\n';
                else if (esc == 'r') s += '\r';
                else if (esc == 't') s += '\t';
                else s += esc;
            } else {
                s += c;
            }
        }
        err = "Unterminated string literal";
        return false;
    }

    bool parseNumber(Value& val, std::string& err) {
        size_t start = m_pos;
        if (m_src[m_pos] == '-') m_pos++;
        while (m_pos < m_src.size() && (std::isdigit(static_cast<unsigned char>(m_src[m_pos])) != 0)) {
            m_pos++;
        }
        if (m_pos < m_src.size() && m_src[m_pos] == '.') {
            m_pos++;
            while (m_pos < m_src.size() && (std::isdigit(static_cast<unsigned char>(m_src[m_pos])) != 0)) {
                m_pos++;
            }
        }
        if (m_pos < m_src.size() && (m_src[m_pos] == 'e' || m_src[m_pos] == 'E')) {
            m_pos++;
            if (m_pos < m_src.size() && (m_src[m_pos] == '+' || m_src[m_pos] == '-')) {
                m_pos++;
            }
            while (m_pos < m_src.size() && (std::isdigit(static_cast<unsigned char>(m_src[m_pos])) != 0)) {
                m_pos++;
            }
        }

        std::string numStr(m_src.substr(start, m_pos - start));
        try {
            double d = std::stod(numStr);
            val.data = d;
            return true;
        } catch (...) {
            err = "Invalid number format: " + numStr;
            return false;
        }
    }

    bool parseBool(Value& val, std::string& err) {
        if (m_src.substr(m_pos, 4) == "true") {
            m_pos += 4;
            val.data = true;
            return true;
        }
        if (m_src.substr(m_pos, 5) == "false") {
            m_pos += 5;
            val.data = false;
            return true;
        }
        err = "Invalid boolean literal";
        return false;
    }

    bool parseNull(Value& val, std::string& err) {
        if (m_src.substr(m_pos, 4) == "null") {
            m_pos += 4;
            val.data = nullptr;
            return true;
        }
        err = "Invalid null literal";
        return false;
    }
};

} // namespace json

std::string ProjectSerializer::serializeToJson(const SplineDocument& doc) {
    std::ostringstream ss;
    ss << std::setprecision(17);

    ss << "{\n";
    ss << "  \"formatVersion\": \"" << CurrentFormatVersion << "\",\n";
    ss << "  \"projectName\": \"" << doc.projectName() << "\",\n";
    ss << "  \"field\": {\n";
    ss << "    \"widthInches\": " << doc.fieldWidthInches() << ",\n";
    ss << "    \"heightInches\": " << doc.fieldHeightInches() << "\n";
    ss << "  },\n";
    ss << "  \"activeSplineIndex\": " << doc.activeSplineIndex() << ",\n";
    ss << "  \"splines\": [\n";

    const auto& splines = doc.splines();
    for (size_t sIdx = 0; sIdx < splines.size(); ++sIdx) {
        const auto& sp = splines[sIdx];
        ss << "    {\n";
        ss << "      \"id\": \"" << sp.id << "\",\n";
        ss << "      \"name\": \"" << sp.name << "\",\n";
        ss << "      \"visible\": " << (sp.visible ? "true" : "false") << ",\n";
        ss << "      \"locked\": " << (sp.locked ? "true" : "false") << ",\n";
        ss << "      \"curveColor\": \"" << sp.curveColor << "\",\n";
        ss << "      \"controlPointColor\": \"" << sp.controlPointColor << "\",\n";
        ss << "      \"polygonColor\": \"" << sp.polygonColor << "\",\n";
        ss << "      \"curveThickness\": " << sp.curveThickness << ",\n";
        ss << "      \"knotMode\": \"" << knotModeToString(sp.knotMode) << "\",\n";

        ss << "      \"headingPlan\": {\n";
        ss << "        \"initialHeadingDeg\": " << sp.path.headingPlan.initialHeadingDeg << ",\n";
        ss << "        \"sections\": [\n";
        for (size_t i = 0; i < sp.path.headingPlan.sections.size(); ++i) {
            const auto& section = sp.path.headingPlan.sections[i];
            ss << "          {\"endU\": " << section.endU
               << ", \"mode\": \"" << headingModeId(section.mode)
               << "\", \"endHeadingDeg\": " << section.endHeadingDeg
               << ", \"targetX\": " << section.target.x
               << ", \"targetY\": " << section.target.y
               << ", \"tangentOffsetDeg\": " << section.tangentOffsetDeg << "}";
            if (i + 1 < sp.path.headingPlan.sections.size()) ss << ",";
            ss << "\n";
        }
        ss << "        ]\n      },\n";

        // Display options
        ss << "      \"displayOptions\": {\n";
        ss << "        \"showCurve\": " << (sp.displayOptions.showCurve ? "true" : "false") << ",\n";
        ss << "        \"showControlPoints\": " << (sp.displayOptions.showControlPoints ? "true" : "false") << ",\n";
        ss << "        \"showControlPolygon\": " << (sp.displayOptions.showControlPolygon ? "true" : "false") << ",\n";
        ss << "        \"showPointIndices\": " << (sp.displayOptions.showPointIndices ? "true" : "false") << ",\n";
        ss << "        \"showKnots\": " << (sp.displayOptions.showKnots ? "true" : "false") << ",\n";
        ss << "        \"showSampleMarkers\": " << (sp.displayOptions.showSampleMarkers ? "true" : "false") << ",\n";
        ss << "        \"showCurvature\": " << (sp.displayOptions.showCurvature ? "true" : "false") << ",\n";
        ss << "        \"showTangent\": " << (sp.displayOptions.showTangent ? "true" : "false") << "\n";
        ss << "      },\n";

        // Control points
        ss << "      \"controlPoints\": [\n";
        const auto& pts = sp.path.spline.controlPoints();
        for (size_t pIdx = 0; pIdx < pts.size(); ++pIdx) {
            ss << "        {\"x\": " << pts[pIdx].x << ", \"y\": " << pts[pIdx].y << "}";
            if (pIdx + 1 < pts.size()) ss << ",";
            ss << "\n";
        }
        ss << "      ],\n";

        // Knots
        ss << "      \"knots\": [";
        const auto& knots = sp.path.spline.knots();
        for (size_t kIdx = 0; kIdx < knots.size(); ++kIdx) {
            ss << knots[kIdx];
            if (kIdx + 1 < knots.size()) ss << ", ";
        }
        ss << "]\n";

        ss << "    }";
        if (sIdx + 1 < splines.size()) ss << ",";
        ss << "\n";
    }

    ss << "  ]\n";
    ss << "}\n";

    return ss.str();
}

bool ProjectSerializer::deserializeFromJson(const std::string& jsonStr, SplineDocument& doc, std::string& errorMsg) {
    json::Parser parser(jsonStr);
    json::Value root;
    if (!parser.parse(root, errorMsg)) {
        return false;
    }

    if (!root.isObject()) {
        errorMsg = "Root JSON element must be an object";
        return false;
    }

    std::string version = root["formatVersion"].asString("1.0.0");
    (void)version; // For future migration

    std::string projName = root["projectName"].asString("Untitled Robot Path");
    int activeIdx = static_cast<int>(root["activeSplineIndex"].asDouble(0.0));

    const auto& splinesArr = root["splines"].asArray();
    if (splinesArr.empty()) {
        errorMsg = "Project file contains no splines";
        return false;
    }

    SplineDocument loaded;
    loaded.clear();
    loaded.setProjectName(projName);

    for (const auto& spVal : splinesArr) {
        if (!spVal.isObject()) continue;

        SplineData sp;
        sp.id = spVal["id"].asString("spline_1");
        sp.name = spVal["name"].asString("Path");
        sp.visible = spVal["visible"].asBool(true);
        sp.locked = spVal["locked"].asBool(false);
        sp.curveColor = spVal["curveColor"].asString("#2196F3");
        sp.controlPointColor = spVal["controlPointColor"].asString("#FF9800");
        sp.polygonColor = spVal["polygonColor"].asString("#78909C");
        sp.curveThickness = spVal["curveThickness"].asDouble(3.0);
        sp.knotMode = stringToKnotMode(spVal["knotMode"].asString("ManualNonUniform"));

        if (spVal.hasKey("displayOptions")) {
            const auto& disp = spVal["displayOptions"];
            sp.displayOptions.showCurve = disp["showCurve"].asBool(true);
            sp.displayOptions.showControlPoints = disp["showControlPoints"].asBool(true);
            sp.displayOptions.showControlPolygon = disp["showControlPolygon"].asBool(true);
            sp.displayOptions.showPointIndices = disp["showPointIndices"].asBool(true);
            sp.displayOptions.showKnots = disp["showKnots"].asBool(false);
            sp.displayOptions.showSampleMarkers = disp["showSampleMarkers"].asBool(false);
            sp.displayOptions.showCurvature = disp["showCurvature"].asBool(false);
            sp.displayOptions.showTangent = disp["showTangent"].asBool(true);
        }

        // Control points
        std::vector<Vec2> points;
        for (const auto& ptVal : spVal["controlPoints"].asArray()) {
            if (ptVal.isObject()) {
                double x = ptVal["x"].asDouble(0.0);
                double y = ptVal["y"].asDouble(0.0);
                points.push_back({x, y});
            }
        }

        // Knots
        std::vector<double> knots;
        for (const auto& kVal : spVal["knots"].asArray()) {
            if (kVal.isNumber()) {
                knots.push_back(kVal.asDouble());
            }
        }

        sp.path.spline.setControlPoints(points);
        sp.path.spline.setKnots(knots);

        // Older projects retain their original tangent heading behavior.
        sp.path.headingPlan.sections.front().endU = sp.path.spline.domainMax();
        if (spVal.hasKey("headingPlan")) {
            const auto& heading = spVal["headingPlan"];
            const double missing = std::numeric_limits<double>::quiet_NaN();
            sp.path.headingPlan.initialHeadingDeg = heading["initialHeadingDeg"].asDouble(missing);
            sp.path.headingPlan.sections.clear();
            double start = sp.path.spline.domainMin();
            for (const auto& value : heading["sections"].asArray()) {
                HeadingSection section;
                section.endU = value["endU"].asDouble(missing);
                section.endHeadingDeg = value["endHeadingDeg"].asDouble(missing);
                section.target = {value["targetX"].asDouble(missing), value["targetY"].asDouble(missing)};
                section.tangentOffsetDeg = value["tangentOffsetDeg"].asDouble(0.0);
                if (!parseHeadingMode(value["mode"].asString(), section.mode) ||
                    !std::isfinite(section.endU) || section.endU <= start + 1e-6 ||
                    section.endU > sp.path.spline.domainMax() || !std::isfinite(section.endHeadingDeg) ||
                    !section.target.isFinite() || !std::isfinite(section.tangentOffsetDeg)) {
                    errorMsg = "Invalid heading section in spline '" + sp.name + "'.";
                    return false;
                }
                sp.path.headingPlan.sections.push_back(section);
                start = section.endU;
            }
            if (sp.path.headingPlan.sections.empty() || start != sp.path.spline.domainMax() ||
                !std::isfinite(sp.path.headingPlan.initialHeadingDeg)) {
                errorMsg = "Heading sections must cover the entire spline u domain.";
                return false;
            }
        }

        auto validation = sp.path.spline.validate();
        if (!validation.valid) {
            errorMsg = "Warning: Spline '" + sp.name + "' has invalid data: " + validation.errorMessage;
            // Still allow loading for repair/debugging
        }

        loaded.splines().push_back(std::move(sp));
    }

    loaded.setActiveSplineIndex(activeIdx);
    loaded.setModified(false);
    doc = std::move(loaded);
    return true;
}

bool ProjectSerializer::saveToFile(const std::string& filePath, const SplineDocument& doc, std::string& errorMsg) {
    std::ofstream ofs(std::filesystem::path(std::u8string(filePath.begin(), filePath.end())));
    if (!ofs.is_open()) {
        errorMsg = "Failed to open file for writing: " + filePath;
        return false;
    }
    std::string jsonStr = serializeToJson(doc);
    ofs << jsonStr;
    if (!ofs.good()) {
        errorMsg = "Failed to write complete JSON data to file";
        return false;
    }
    return true;
}

bool ProjectSerializer::loadFromFile(const std::string& filePath, SplineDocument& doc, std::string& errorMsg) {
    std::ifstream ifs(std::filesystem::path(std::u8string(filePath.begin(), filePath.end())));
    if (!ifs.is_open()) {
        errorMsg = "Failed to open file for reading: " + filePath;
        return false;
    }
    std::stringstream buffer;
    buffer << ifs.rdbuf();
    return deserializeFromJson(buffer.str(), doc, errorMsg);
}

} // namespace cnubs
