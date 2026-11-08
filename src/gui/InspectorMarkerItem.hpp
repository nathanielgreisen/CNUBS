#pragma once

#include <QGraphicsItem>
#include <QColor>
#include "editor/motion/Vec2.hpp"

namespace cnubs {

class InspectorMarkerItem : public QGraphicsItem {
public:
    enum { Type = UserType + 3 };

    explicit InspectorMarkerItem(QGraphicsItem* parent = nullptr);

    int type() const override { return Type; }

    void setSample(const Vec2& fieldPos, const Vec2& tangent, double curvature, bool inBounds, double heading);
    void setShowTangent(bool show) { m_showTangent = show; update(); }
    void setShowCurvature(bool show) { m_showCurvature = show; update(); }

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    Vec2 m_fieldPos{0.0, 0.0};
    Vec2 m_tangent{1.0, 0.0};
    double m_curvature{0.0};
    double m_heading{0.0};
    bool m_inBounds{true};
    bool m_showTangent{true};
    bool m_showCurvature{false};
};

} // namespace cnubs
