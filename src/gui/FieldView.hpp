#pragma once

#include <QGraphicsView>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QKeyEvent>

namespace cnubs {

class FieldView : public QGraphicsView {
    Q_OBJECT

public:
    explicit FieldView(QWidget* parent = nullptr);

    void fitField();
    void resetZoom();
    [[nodiscard]] double zoomLevel() const noexcept { return m_currentScale; }

signals:
    void zoomChanged(double zoomPercent);

protected:
    void wheelEvent(QWheelEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    void applyScale(double factor, const QPointF& anchorScene);

    double m_currentScale{1.0};
    bool m_isPanning{false};
    bool m_spacePressed{false};
    QPoint m_panStart;
};

} // namespace cnubs
