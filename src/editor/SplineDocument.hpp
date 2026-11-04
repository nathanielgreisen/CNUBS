#pragma once

#include "editor/SplineData.hpp"
#include <vector>
#include <string>
#include <memory>
#include <functional>

namespace cnubs {

class SplineDocument {
public:
    SplineDocument();

    void clear();
    void resetToDefault();

    [[nodiscard]] const std::string& projectName() const noexcept { return m_projectName; }
    void setProjectName(std::string name) { m_projectName = std::move(name); m_modified = true; }

    [[nodiscard]] double fieldWidthInches() const noexcept { return m_fieldWidth; }
    [[nodiscard]] double fieldHeightInches() const noexcept { return m_fieldHeight; }

    [[nodiscard]] const std::vector<SplineData>& splines() const noexcept { return m_splines; }
    [[nodiscard]] std::vector<SplineData>& splines() noexcept { return m_splines; }

    [[nodiscard]] int activeSplineIndex() const noexcept { return m_activeSplineIndex; }
    void setActiveSplineIndex(int index);

    [[nodiscard]] SplineData* activeSpline();
    [[nodiscard]] const SplineData* activeSpline() const;

    [[nodiscard]] SplineData* findSplineById(const std::string& id);
    [[nodiscard]] const SplineData* findSplineById(const std::string& id) const;

    // Spline management
    std::string addSpline(const std::string& name = "");
    bool duplicateSpline(int index);
    bool removeSpline(int index);
    bool moveSplineUp(int index);
    bool moveSplineDown(int index);

    [[nodiscard]] bool isModified() const noexcept { return m_modified; }
    void setModified(bool mod = true) noexcept { m_modified = mod; }

    // Unique ID generation
    [[nodiscard]] std::string nextId();

private:
    std::string m_projectName{"Untitled Robot Path"};
    double m_fieldWidth{144.0};
    double m_fieldHeight{144.0};
    std::vector<SplineData> m_splines;
    int m_activeSplineIndex{0};
    bool m_modified{false};
    int m_idCounter{1};
};

} // namespace cnubs
