#pragma once

#include <QGraphicsScene>
#include <QColor>
#include <memory>
#include <vector>
#include "../core/SplineDocument.hpp"
#include "SplinePathItem.hpp"
#include "ControlPointItem.hpp"
#include "InspectorMarkerItem.hpp"
#include "FieldBackgroundItem.hpp"

namespace cnubs {

class FieldScene : public QGraphicsScene {
    Q_OBJECT

public:
    explicit FieldScene(SplineDocument& doc, QObject* parent = nullptr);

    void rebuildScene();
    void updateActiveSplineCurve();
    void updateInspector(double u);
    void hideInspectorMarker();

    void setSnapInterval(double snapInches);
    void setConstrainToField(bool constrain);
    void setSelectedPointIndex(int index);

    [[nodiscard]] double snapInterval() const noexcept { return m_snapInterval; }
    [[nodiscard]] bool constrainToField() const noexcept { return m_constrainToField; }

signals:
    void controlPointMoved(int splineIndex, int pointIndex, const Vec2& newPos, bool finished);
    void controlPointSelected(int pointIndex);
    void curveClicked(double u);
    void cursorFieldPositionChanged(const Vec2& fieldPos);

protected:
    void mousePressEvent(QGraphicsSceneMouseEvent* event) override;
    void mouseMoveEvent(QGraphicsSceneMouseEvent* event) override;

private:
    SplineDocument& m_doc;
    std::unique_ptr<FieldBackgroundItem> m_backgroundItem;
    std::vector<std::unique_ptr<SplinePathItem>> m_pathItems;
    std::vector<std::unique_ptr<ControlPointItem>> m_pointItems;
    std::unique_ptr<InspectorMarkerItem> m_inspectorMarker;
    HeadingProfile m_headingProfile;

    double m_snapInterval{0.0};
    bool m_constrainToField{false};
    int m_selectedPointIndex{-1};
};

} // namespace cnubs
