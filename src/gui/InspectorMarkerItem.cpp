#include "InspectorMarkerItem.hpp"
#include "../core/FieldTransform.hpp"
#include <QPainter>
#include <cmath>

namespace cnubs {

InspectorMarkerItem::InspectorMarkerItem(QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    setZValue(20.0);
}

void InspectorMarkerItem::setSample(const Vec2& fieldPos, const Vec2& tangent, double curvature, bool inBounds, double heading) {
    prepareGeometryChange();
    m_fieldPos = fieldPos;
    m_tangent = tangent;
    m_curvature = curvature;
    m_heading = heading;
    m_inBounds = inBounds;

    Vec2 scenePos = FieldTransform::fieldToScene(fieldPos);
    setPos(scenePos.x, scenePos.y);
    update();
}

QRectF InspectorMarkerItem::boundingRect() const {
    qreal r = 35.0;
    if (m_showCurvature && std::abs(m_curvature) > 1e-4) {
        double radius = std::min(1.0 / std::abs(m_curvature), 100.0);
        r = std::max(r, radius + 10.0);
    }
    return QRectF(-r, -r, 2.0 * r, 2.0 * r);
}

void InspectorMarkerItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing, true);

    // Robot heading arrow; curvature still uses the geometric path tangent.
    if (m_showTangent) {
        Vec2 sceneTan = FieldTransform::fieldToScene({std::cos(m_heading), std::sin(m_heading)});
        QPointF p0(0, 0);
        QPointF p1(sceneTan.x * 18.0, sceneTan.y * 18.0);

        painter->setPen(QPen(QColor(255, 64, 129), 0.8)); // Pink tangent arrow
        painter->drawLine(p0, p1);

        // Arrow head
        double angle = std::atan2(p1.y(), p1.x());
        double arrowSize = 1.5;
        QPointF a1 = p1 - QPointF(arrowSize * std::cos(angle - 0.5), arrowSize * std::sin(angle - 0.5));
        QPointF a2 = p1 - QPointF(arrowSize * std::cos(angle + 0.5), arrowSize * std::sin(angle + 0.5));
        painter->drawLine(p1, a1);
        painter->drawLine(p1, a2);
    }

    // Curvature circle (osculating circle)
    if (m_showCurvature && std::abs(m_curvature) > 1e-4) {
        double R = 1.0 / m_curvature; // signed radius
        // Normal vector in field: n = (-tangent.y, tangent.x)
        Vec2 normalField(-m_tangent.y, m_tangent.x);
        Vec2 centerField = m_fieldPos + (normalField * R);
        Vec2 centerScene = FieldTransform::fieldToScene(centerField);
        QPointF localCenter = QPointF(centerScene.x - pos().x(), centerScene.y - pos().y());

        painter->setPen(QPen(QColor(100, 221, 23, 160), 0.5, Qt::DashLine));
        painter->setBrush(Qt::NoBrush);
        painter->drawEllipse(localCenter, std::abs(R), std::abs(R));
    }

    // Central marker dot
    painter->setPen(QPen(Qt::white, 0.4));
    painter->setBrush(m_inBounds ? QColor(255, 64, 129) : QColor(244, 67, 54));
    painter->drawEllipse(QPointF(0, 0), 1.0, 1.0);
}

} // namespace cnubs
