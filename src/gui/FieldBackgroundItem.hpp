#pragma once

#include <QGraphicsItem>
#include <QPixmap>
#include <QPainter>

namespace cnubs {

class FieldBackgroundItem : public QGraphicsItem {
public:
    enum { Type = UserType + 10 };

    explicit FieldBackgroundItem(QGraphicsItem* parent = nullptr);

    int type() const override { return Type; }

    void loadPixmap();

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    QPixmap m_pixmap;
};

} // namespace cnubs
