#pragma once

#include <QGraphicsItem>
#include <QColor>
#include "editor/motion/Vec2.hpp"
#include <functional>

namespace cnubs {

class ControlPointItem : public QGraphicsItem {
public:
    enum { Type = UserType + 1 };

    using PositionChangeCallback = std::function<void(int pointIndex, const Vec2& newFieldPos, bool finished)>;

    ControlPointItem(
        int pointIndex,
        const Vec2& fieldPos,
        const QColor& color,
        PositionChangeCallback callback,
        QGraphicsItem* parent = nullptr
    );

    int type() const override { return Type; }

    [[nodiscard]] int pointIndex() const noexcept { return m_pointIndex; }
    void setPointIndex(int index);

    [[nodiscard]] Vec2 fieldPosition() const noexcept { return m_fieldPos; }
    void setFieldPosition(const Vec2& pos);

    void setColor(const QColor& color);
    void setSnapInterval(double snapInches) { m_snapInterval = snapInches; }
    void setConstrainToField(bool constrain) { m_constrainToField = constrain; }

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

protected:
    void mousePressEvent(QGraphicsSceneMouseEvent* event) override;
    void mouseMoveEvent(QGraphicsSceneMouseEvent* event) override;
    void mouseReleaseEvent(QGraphicsSceneMouseEvent* event) override;

private:
    int m_pointIndex;
    Vec2 m_fieldPos;
    Vec2 m_dragStartFieldPos;
    QColor m_color;
    double m_snapInterval{0.0};
    bool m_constrainToField{false};
    bool m_isDragging{false};
    PositionChangeCallback m_callback;

    static constexpr qreal Radius = 1.2;
};

} // namespace cnubs
