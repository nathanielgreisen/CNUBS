#include "editor/SplineDocument.hpp"
#include <algorithm>

namespace cnubs {

SplineDocument::SplineDocument() {
    resetToDefault();
}

void SplineDocument::clear() {
    m_splines.clear();
    m_activeSplineIndex = -1;
    m_modified = true;
}

void SplineDocument::resetToDefault() {
    m_splines.clear();
    m_projectName = "Untitled Robot Path";
    m_fieldWidth = 144.0;
    m_fieldHeight = 144.0;
    m_idCounter = 1;

    SplineData defSpline = SplineData::createDefault("spline_1", "Main Path");
    m_splines.push_back(std::move(defSpline));
    m_activeSplineIndex = 0;
    m_modified = false;
}

std::string SplineDocument::nextId() {
    return "spline_" + std::to_string(++m_idCounter);
}

void SplineDocument::setActiveSplineIndex(int index) {
    if (index >= 0 && index < static_cast<int>(m_splines.size())) {
        m_activeSplineIndex = index;
    } else if (m_splines.empty()) {
        m_activeSplineIndex = -1;
    }
}

SplineData* SplineDocument::activeSpline() {
    if (m_activeSplineIndex >= 0 && m_activeSplineIndex < static_cast<int>(m_splines.size())) {
        return &m_splines[m_activeSplineIndex];
    }
    return nullptr;
}

const SplineData* SplineDocument::activeSpline() const {
    if (m_activeSplineIndex >= 0 && m_activeSplineIndex < static_cast<int>(m_splines.size())) {
        return &m_splines[m_activeSplineIndex];
    }
    return nullptr;
}

SplineData* SplineDocument::findSplineById(const std::string& id) {
    for (auto& s : m_splines) {
        if (s.id == id) return &s;
    }
    return nullptr;
}

const SplineData* SplineDocument::findSplineById(const std::string& id) const {
    for (const auto& s : m_splines) {
        if (s.id == id) return &s;
    }
    return nullptr;
}

std::string SplineDocument::addSpline(const std::string& name) {
    std::string id = nextId();
    std::string splineName = name.empty() ? ("Path " + std::to_string(m_splines.size() + 1)) : name;

    static const std::string palette[] = {
        "#2196F3", "#4CAF50", "#E91E63", "#9C27B0", "#FF9800", "#00BCD4", "#FFEB3B"
    };
    std::string color = palette[m_splines.size() % 7];

    SplineData data = SplineData::createDefault(id, splineName);
    data.curveColor = color;
    m_splines.push_back(std::move(data));
    m_activeSplineIndex = static_cast<int>(m_splines.size()) - 1;
    m_modified = true;
    return id;
}

bool SplineDocument::duplicateSpline(int index) {
    if (index < 0 || index >= static_cast<int>(m_splines.size())) {
        return false;
    }

    SplineData dup = m_splines[index];
    dup.id = nextId();
    dup.name += " (Copy)";

    // Slight offset for visual distinction
    auto pts = dup.path.spline.controlPoints();
    for (auto& p : pts) {
        p.x += 6.0;
        p.y += 6.0;
    }
    dup.path.spline.setControlPoints(pts);

    m_splines.insert(m_splines.begin() + index + 1, std::move(dup));
    m_activeSplineIndex = index + 1;
    m_modified = true;
    return true;
}

bool SplineDocument::removeSpline(int index) {
    if (index < 0 || index >= static_cast<int>(m_splines.size())) {
        return false;
    }

    m_splines.erase(m_splines.begin() + index);
    if (m_activeSplineIndex >= static_cast<int>(m_splines.size())) {
        m_activeSplineIndex = static_cast<int>(m_splines.size()) - 1;
    }
    m_modified = true;
    return true;
}

bool SplineDocument::moveSplineUp(int index) {
    if (index <= 0 || index >= static_cast<int>(m_splines.size())) {
        return false;
    }
    std::swap(m_splines[index], m_splines[index - 1]);
    if (m_activeSplineIndex == index) {
        m_activeSplineIndex = index - 1;
    } else if (m_activeSplineIndex == index - 1) {
        m_activeSplineIndex = index;
    }
    m_modified = true;
    return true;
}

bool SplineDocument::moveSplineDown(int index) {
    if (index < 0 || index + 1 >= static_cast<int>(m_splines.size())) {
        return false;
    }
    std::swap(m_splines[index], m_splines[index + 1]);
    if (m_activeSplineIndex == index) {
        m_activeSplineIndex = index + 1;
    } else if (m_activeSplineIndex == index + 1) {
        m_activeSplineIndex = index;
    }
    m_modified = true;
    return true;
}

} // namespace cnubs
