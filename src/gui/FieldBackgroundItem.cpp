#include "FieldBackgroundItem.hpp"
#include "../core/FieldTransform.hpp"
#include <QCoreApplication>
#include <QFileInfo>
#include <iostream>

namespace cnubs {

FieldBackgroundItem::FieldBackgroundItem(QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    setZValue(-100.0);
    setAcceptedMouseButtons(Qt::NoButton);
    loadPixmap();
}

void FieldBackgroundItem::loadPixmap() {
    const QString candidates[] = {
        ":/field_background.png",
        ":/field_background.jpg",
        QCoreApplication::applicationDirPath() + "/../Resources/field_background.png",
        QCoreApplication::applicationDirPath() + "/../Resources/field_background.jpg",
        QCoreApplication::applicationDirPath() + "/resources/field_background.png",
        QCoreApplication::applicationDirPath() + "/resources/field_background.jpg",
        "resources/field_background.png",
        "resources/field_background.jpg",
        "/Users/nathanielgreisen/Documents/CNUBS/resources/field_background.png",
        "/Users/nathanielgreisen/Documents/CNUBS/resources/field_background.jpg"
    };

    for (const auto& path : candidates) {
        if (m_pixmap.load(path)) {
            std::cout << "[FieldBackgroundItem] Loaded field background from: " << path.toStdString()
                      << " (" << m_pixmap.width() << "x" << m_pixmap.height() << ")" << std::endl;
            break;
        }
    }

    if (m_pixmap.isNull()) {
        std::cerr << "[FieldBackgroundItem] Warning: Could not load field background image!" << std::endl;
    }
}

QRectF FieldBackgroundItem::boundingRect() const {
    constexpr double half = FieldTransform::HalfFieldInches;
    return QRectF(-half, -half, 2.0 * half, 2.0 * half);
}

void FieldBackgroundItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    constexpr double half = FieldTransform::HalfFieldInches;
    QRectF fieldRect(-half, -half, 2.0 * half, 2.0 * half);

    if (!m_pixmap.isNull()) {
        painter->setRenderHint(QPainter::SmoothPixmapTransform, true);
        painter->drawPixmap(fieldRect, m_pixmap, m_pixmap.rect());
    } else {
        // Fallback dark background
        painter->fillRect(fieldRect, QColor(33, 33, 33));
    }

    // Outer boundary border
    QPen borderPen(QColor(220, 220, 220), 1.2, Qt::SolidLine);
    painter->setPen(borderPen);
    painter->drawRect(fieldRect);

    // Origin crosshair indicator
    painter->setPen(QPen(QColor(255, 235, 59, 200), 0.8, Qt::DashLine));
    painter->drawLine(QPointF(-2.0, 0.0), QPointF(2.0, 0.0));
    painter->drawLine(QPointF(0.0, -2.0), QPointF(0.0, 2.0));
}

} // namespace cnubs
