#include "SplinePathItem.hpp"
#include "editor/FieldTransform.hpp"
#include <QPainter>

namespace cnubs {

SplinePathItem::SplinePathItem(QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    setZValue(5.0);
}

QRectF SplinePathItem::boundingRect() const {
    return m_bounds.adjusted(-10.0, -10.0, 10.0, 10.0);
}

void SplinePathItem::updateSpline(const SplineData& splineData) {
    prepareGeometryChange();
    rebuildPaths(splineData);
    update();
}

void SplinePathItem::rebuildPaths(const SplineData& splineData) {
    m_curvePath.clear();
    m_polygonPath.clear();
    m_knotPoints.clear();
    m_sampleMarkers.clear();

    m_curveColor = QColor(QString::fromStdString(splineData.curveColor));
    m_polygonColor = QColor(QString::fromStdString(splineData.polygonColor));
    m_thickness = splineData.curveThickness;

    m_showCurve = splineData.displayOptions.showCurve;
    m_showPolygon = splineData.displayOptions.showControlPolygon;
    m_showKnots = splineData.displayOptions.showKnots;
    m_showSampleMarkers = splineData.displayOptions.showSampleMarkers;

    const auto& spline = splineData.path.spline;
    const auto& pts = spline.controlPoints();

    // 1. Build control polygon
    if (m_showPolygon && pts.size() >= 2) {
        Vec2 p0Scene = FieldTransform::fieldToScene(pts[0]);
        m_polygonPath.moveTo(p0Scene.x, p0Scene.y);
        for (size_t i = 1; i < pts.size(); ++i) {
            Vec2 piScene = FieldTransform::fieldToScene(pts[i]);
            m_polygonPath.lineTo(piScene.x, piScene.y);
        }
    }

    if (!spline.isValid()) {
        m_bounds = m_polygonPath.boundingRect();
        return;
    }

    // 2. Build dense, smooth curve path
    // Adaptive sampling: 300 segments provides sub-pixel smoothness even when zoomed in
    constexpr int RenderSegments = 300;
    const double uMin = spline.domainMin();
    const double uMax = spline.domainMax();
    const double du = (uMax - uMin) / RenderSegments;

    Vec2 startP = spline.evaluate(uMin);
    Vec2 startScene = FieldTransform::fieldToScene(startP);
    m_curvePath.moveTo(startScene.x, startScene.y);

    m_hasOutOfBounds = !FieldTransform::isWithinField(startP);

    for (int i = 1; i <= RenderSegments; ++i) {
        double u = (i == RenderSegments) ? uMax : (uMin + i * du);
        Vec2 p = spline.evaluate(u);
        Vec2 sceneP = FieldTransform::fieldToScene(p);
        m_curvePath.lineTo(sceneP.x, sceneP.y);

        if (!FieldTransform::isWithinField(p)) {
            m_hasOutOfBounds = true;
        }
    }

    // 3. Knot projections on curve
    if (m_showKnots) {
        const auto& knots = spline.knots();
        for (size_t i = 4; i <= pts.size(); ++i) {
            double u = knots[i];
            Vec2 pt = spline.evaluate(u);
            Vec2 ptScene = FieldTransform::fieldToScene(pt);
            m_knotPoints.emplace_back(ptScene.x, ptScene.y);
        }
    }

    // 4. Sample markers (for previewing export points)
    if (m_showSampleMarkers) {
        auto samples = spline.sampleByArcLength(50);
        for (const auto& s : samples) {
            Vec2 scenePt = FieldTransform::fieldToScene(s.position);
            m_sampleMarkers.emplace_back(scenePt.x, scenePt.y);
        }
    }

    m_bounds = m_curvePath.boundingRect().united(m_polygonPath.boundingRect());
}

void SplinePathItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing, true);

    // Draw control polygon
    if (m_showPolygon && !m_polygonPath.isEmpty()) {
        QPen polyPen(m_polygonColor, 0.35, Qt::DashLine);
        painter->setPen(polyPen);
        painter->drawPath(m_polygonPath);
    }

    // Draw curve
    if (m_showCurve && !m_curvePath.isEmpty()) {
        qreal w = static_cast<qreal>(std::max(0.2, m_thickness));
        QPen curvePen(m_curveColor, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        painter->setPen(curvePen);
        painter->drawPath(m_curvePath);
    }

    // Draw projected knot markers
    if (m_showKnots && !m_knotPoints.empty()) {
        painter->setPen(QPen(Qt::white, 0.4));
        painter->setBrush(QColor(0, 188, 212)); // Cyan dot
        for (const auto& pt : m_knotPoints) {
            painter->drawEllipse(pt, 0.8, 0.8);
        }
    }

    // Draw sample preview markers
    if (m_showSampleMarkers && !m_sampleMarkers.empty()) {
        painter->setPen(QPen(Qt::yellow, 0.3));
        painter->setBrush(QColor(255, 235, 59, 180));
        for (const auto& pt : m_sampleMarkers) {
            painter->drawEllipse(pt, 0.4, 0.4);
        }
    }
}

} // namespace cnubs
