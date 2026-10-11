#include "FieldView.hpp"
#include "../core/FieldTransform.hpp"
#include <QScrollBar>
#include <cmath>

namespace cnubs {

FieldView::FieldView(QWidget* parent)
    : QGraphicsView(parent) {
    setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform | QPainter::TextAntialiasing);
    setDragMode(NoDrag);
    setTransformationAnchor(AnchorUnderMouse);
    setResizeAnchor(AnchorViewCenter);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setFrameShape(NoFrame);
    setBackgroundBrush(QColor(24, 24, 24));
    setMouseTracking(true);
}

void FieldView::fitField() {
    if (!scene()) return;

    QRectF fieldRect(-FieldTransform::HalfFieldInches - 8.0,
                     -FieldTransform::HalfFieldInches - 8.0,
                     FieldTransform::FieldSizeInches + 16.0,
                     FieldTransform::FieldSizeInches + 16.0);
    fitInView(fieldRect, Qt::KeepAspectRatio);

    m_currentScale = transform().m11();
    emit zoomChanged(m_currentScale * 100.0);
}

void FieldView::resetZoom() {
    resetTransform();
    m_currentScale = 1.0;
    fitField();
}

void FieldView::applyScale(double factor, const QPointF& anchorScene) {
    double newScale = m_currentScale * factor;
    if (newScale < 0.1 || newScale > 25.0) return;

    m_currentScale = newScale;
    scale(factor, factor);
    emit zoomChanged(m_currentScale * 100.0);
}

void FieldView::wheelEvent(QWheelEvent* event) {
    double factor = (event->angleDelta().y() > 0) ? 1.15 : (1.0 / 1.15);
    QPointF anchor = mapToScene(event->position().toPoint());
    applyScale(factor, anchor);
    event->accept();
}

void FieldView::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton || (event->button() == Qt::LeftButton && m_spacePressed)) {
        m_isPanning = true;
        m_panStart = event->pos();
        setCursor(Qt::ClosedHandCursor);
        event->accept();
        return;
    }
    QGraphicsView::mousePressEvent(event);
}

void FieldView::mouseMoveEvent(QMouseEvent* event) {
    if (m_isPanning) {
        QPoint delta = event->pos() - m_panStart;
        m_panStart = event->pos();
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
        verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());
        event->accept();
        return;
    }
    QGraphicsView::mouseMoveEvent(event);
}

void FieldView::mouseReleaseEvent(QMouseEvent* event) {
    if (m_isPanning && (event->button() == Qt::MiddleButton || event->button() == Qt::LeftButton)) {
        m_isPanning = false;
        setCursor(m_spacePressed ? Qt::OpenHandCursor : Qt::ArrowCursor);
        event->accept();
        return;
    }
    QGraphicsView::mouseReleaseEvent(event);
}

void FieldView::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
        m_spacePressed = true;
        setCursor(Qt::OpenHandCursor);
        event->accept();
        return;
    }
    if (event->key() == Qt::Key_F) {
        fitField();
        event->accept();
        return;
    }
    QGraphicsView::keyPressEvent(event);
}

void FieldView::keyReleaseEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
        m_spacePressed = false;
        setCursor(Qt::ArrowCursor);
        event->accept();
        return;
    }
    QGraphicsView::keyReleaseEvent(event);
}

void FieldView::resizeEvent(QResizeEvent* event) {
    QGraphicsView::resizeEvent(event);
    fitField();
}

} // namespace cnubs
