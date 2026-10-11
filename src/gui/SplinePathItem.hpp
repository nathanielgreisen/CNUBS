#pragma once

#include <QGraphicsItem>
#include <QPainterPath>
#include <QColor>
#include "../core/SplineData.hpp"

namespace cnubs {

class SplinePathItem : public QGraphicsItem {
public:
    enum { Type = UserType + 2 };

    explicit SplinePathItem(QGraphicsItem* parent = nullptr);

    int type() const override { return Type; }

    void updateSpline(const SplineData& splineData);

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    void rebuildPaths(const SplineData& splineData);

    QRectF m_bounds;
    QPainterPath m_curvePath;
    QPainterPath m_polygonPath;
    std::vector<QPointF> m_knotPoints;
    std::vector<QPointF> m_sampleMarkers;

    QColor m_curveColor{"#2196F3"};
    QColor m_polygonColor{"#78909C"};
    double m_thickness{3.0};
    bool m_showCurve{true};
    bool m_showPolygon{true};
    bool m_showKnots{false};
    bool m_showSampleMarkers{false};
    bool m_hasOutOfBounds{false};
};

} // namespace cnubs
