#include "ControlPointItem.hpp"
#include "../core/FieldTransform.hpp"
#include <QPainter>
#include <QGraphicsSceneMouseEvent>
#include <QCursor>
#include <QFont>

namespace cnubs {

ControlPointItem::ControlPointItem(
    int pointIndex,
    const Vec2& fieldPos,
    const QColor& color,
    PositionChangeCallback callback,
    QGraphicsItem* parent
) : QGraphicsItem(parent),
    m_pointIndex(pointIndex),
    m_fieldPos(fieldPos),
    m_dragStartFieldPos(fieldPos),
    m_color(color),
    m_callback(std::move(callback)) {
    setFlags(ItemIsSelectable | ItemSendsGeometryChanges);
    setCursor(Qt::PointingHandCursor);
    setFieldPosition(fieldPos);
    setZValue(10.0);
}

void ControlPointItem::setPointIndex(int index) {
    m_pointIndex = index;
    update();
}

void ControlPointItem::setFieldPosition(const Vec2& pos) {
    m_fieldPos = pos;
    Vec2 scenePos = FieldTransform::fieldToScene(pos);
    setPos(scenePos.x, scenePos.y);
    update();
}

void ControlPointItem::setColor(const QColor& color) {
    m_color = color;
    update();
}

QRectF ControlPointItem::boundingRect() const {
    constexpr qreal pad = 3.5;
    return QRectF(-pad, -pad, 2.0 * pad, 2.0 * pad);
}

void ControlPointItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing, true);

    bool inBounds = FieldTransform::isWithinField(m_fieldPos);
    QColor fill = inBounds ? m_color : QColor(244, 67, 54); // Red warning if out of bounds

    if (isSelected()) {
        // Outer selection halo
        painter->setPen(QPen(QColor(255, 235, 59, 220), 0.8, Qt::SolidLine));
        painter->setBrush(Qt::NoBrush);
        painter->drawEllipse(QPointF(0, 0), Radius + 0.8, Radius + 0.8);
    }

    // Point body
    painter->setPen(QPen(Qt::white, 0.4));
    painter->setBrush(fill);
    painter->drawEllipse(QPointF(0, 0), Radius, Radius);

    // Index text
    painter->setPen(QColor(240, 240, 240));
    QFont font = painter->font();
    font.setPointSize(6);
    font.setBold(true);
    painter->setFont(font);
    QString idxText = QString::number(m_pointIndex);
    painter->drawText(QRectF(Radius + 0.6, -Radius - 2.0, 14, 2 * Radius + 4.0), Qt::AlignVCenter | Qt::AlignLeft, idxText);
}

void ControlPointItem::mousePressEvent(QGraphicsSceneMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        m_isDragging = true;
        m_dragStartFieldPos = m_fieldPos;
        event->accept();
    } else {
        QGraphicsItem::mousePressEvent(event);
    }
}

void ControlPointItem::mouseMoveEvent(QGraphicsSceneMouseEvent* event) {
    if (m_isDragging) {
        QPointF scenePt = event->scenePos();
        Vec2 fieldPt = FieldTransform::sceneToField(Vec2(scenePt.x(), scenePt.y()));

        // Check modifier keys: Shift or Alt disables snapping
        bool disableSnap = (event->modifiers() & (Qt::ShiftModifier | Qt::AltModifier));
        if (!disableSnap && m_snapInterval > 0.0) {
            fieldPt = FieldTransform::snapToGrid(fieldPt, m_snapInterval);
        }

        if (m_constrainToField) {
            fieldPt.x = std::clamp(fieldPt.x, -72.0, 72.0);
            fieldPt.y = std::clamp(fieldPt.y, -72.0, 72.0);
        }

        setFieldPosition(fieldPt);
        if (m_callback) {
            m_callback(m_pointIndex, fieldPt, false);
        }
        event->accept();
    } else {
        QGraphicsItem::mouseMoveEvent(event);
    }
}

void ControlPointItem::mouseReleaseEvent(QGraphicsSceneMouseEvent* event) {
    if (m_isDragging && event->button() == Qt::LeftButton) {
        m_isDragging = false;
        if (m_callback) {
            m_callback(m_pointIndex, m_fieldPos, true); // Finished drag: push undo
        }
        event->accept();
    } else {
        QGraphicsItem::mouseReleaseEvent(event);
    }
}

} // namespace cnubs
