#include "FieldScene.hpp"
#include "editor/FieldTransform.hpp"
#include <QCoreApplication>
#include <QPainter>
#include <QGraphicsSceneMouseEvent>
#include <QFont>
#include <cmath>

namespace cnubs {

FieldScene::FieldScene(SplineDocument& doc, QObject* parent)
    : QGraphicsScene(parent), m_doc(doc) {
    // Exact 144x144 scene bounds centered at (0, 0)
    setSceneRect(-FieldTransform::HalfFieldInches, -FieldTransform::HalfFieldInches,
                 FieldTransform::FieldSizeInches, FieldTransform::FieldSizeInches);

    m_backgroundItem = std::make_unique<FieldBackgroundItem>();
    addItem(m_backgroundItem.get());

    m_inspectorMarker = std::make_unique<InspectorMarkerItem>();
    m_inspectorMarker->setVisible(false);
    addItem(m_inspectorMarker.get());

    rebuildScene();
}

void FieldScene::setSnapInterval(double snapInches) {
    m_snapInterval = snapInches;
    for (auto& item : m_pointItems) {
        if (item) item->setSnapInterval(snapInches);
    }
}

void FieldScene::setConstrainToField(bool constrain) {
    m_constrainToField = constrain;
    for (auto& item : m_pointItems) {
        if (item) item->setConstrainToField(constrain);
    }
}

void FieldScene::setSelectedPointIndex(int index) {
    m_selectedPointIndex = index;
    for (size_t i = 0; i < m_pointItems.size(); ++i) {
        if (m_pointItems[i]) {
            m_pointItems[i]->setSelected(static_cast<int>(i) == index);
        }
    }
    update();
}

void FieldScene::rebuildScene() {
    const auto* active = m_doc.activeSpline();
    m_headingProfile = active ? HeadingProfile(active->path.spline, active->path.headingPlan) : HeadingProfile{};
    // Clear old items (except inspector)
    for (auto& item : m_pathItems) {
        if (item) removeItem(item.get());
    }
    m_pathItems.clear();

    for (auto& item : m_pointItems) {
        if (item) removeItem(item.get());
    }
    m_pointItems.clear();

    const auto& splines = m_doc.splines();
    int activeIdx = m_doc.activeSplineIndex();

    // 1. Add spline path items
    for (size_t i = 0; i < splines.size(); ++i) {
        const auto& sp = splines[i];
        if (!sp.visible) continue;

        auto pathItem = std::make_unique<SplinePathItem>();
        pathItem->updateSpline(sp);
        addItem(pathItem.get());
        m_pathItems.push_back(std::move(pathItem));
    }

    // 2. Add control point handles for active spline only if visible and unlocked
    if (activeIdx >= 0 && activeIdx < static_cast<int>(splines.size())) {
        const auto& activeSp = splines[activeIdx];
        if (activeSp.visible && !activeSp.locked) {
            const auto& pts = activeSp.path.spline.controlPoints();
            QColor ptColor(QString::fromStdString(activeSp.controlPointColor));

            for (size_t i = 0; i < pts.size(); ++i) {
                int ptIdx = static_cast<int>(i);
                auto ptItem = std::make_unique<ControlPointItem>(
                    ptIdx,
                    pts[i],
                    ptColor,
                    [this, activeIdx](int index, const Vec2& newPos, bool finished) {
                        emit controlPointMoved(activeIdx, index, newPos, finished);
                    }
                );
                ptItem->setSnapInterval(m_snapInterval);
                ptItem->setConstrainToField(m_constrainToField);
                ptItem->setSelected(ptIdx == m_selectedPointIndex);

                addItem(ptItem.get());
                m_pointItems.push_back(std::move(ptItem));
            }
        } else {
            hideInspectorMarker();
        }
    } else {
        hideInspectorMarker();
    }

    update();
}

void FieldScene::updateActiveSplineCurve() {
    int activeIdx = m_doc.activeSplineIndex();
    if (activeIdx < 0 || activeIdx >= static_cast<int>(m_doc.splines().size())) {
        hideInspectorMarker();
        return;
    }

    const auto& activeSp = m_doc.splines()[activeIdx];
    m_headingProfile = HeadingProfile(activeSp.path.spline, activeSp.path.headingPlan);
    if (!activeSp.visible) {
        rebuildScene();
        hideInspectorMarker();
        return;
    }

    const auto& pts = activeSp.path.spline.controlPoints();

    // Update control point items positions
    if (pts.size() == m_pointItems.size()) {
        for (size_t i = 0; i < pts.size(); ++i) {
            m_pointItems[i]->setFieldPosition(pts[i]);
            m_pointItems[i]->setSelected(static_cast<int>(i) == m_selectedPointIndex);
        }
    } else {
        rebuildScene();
        return;
    }

    // Update the path item for the active spline
    int visibleIdx = 0;
    for (size_t i = 0; i < m_doc.splines().size(); ++i) {
        if (!m_doc.splines()[i].visible) continue;
        if (static_cast<int>(i) == activeIdx && visibleIdx < static_cast<int>(m_pathItems.size())) {
            m_pathItems[visibleIdx]->updateSpline(activeSp);
            break;
        }
        visibleIdx++;
    }

    update();
}

void FieldScene::updateInspector(double u) {
    const auto* sp = m_doc.activeSpline();
    if (!sp || !sp->path.spline.isValid() || !sp->visible || !m_headingProfile.valid()) {
        hideInspectorMarker();
        return;
    }

    Vec2 pos = sp->path.spline.evaluate(u);
    Vec2 tan = sp->path.spline.unitTangent(u);
    double curv = sp->path.spline.curvature(u);
    bool inBounds = FieldTransform::isWithinField(pos);

    m_inspectorMarker->setSample(pos, tan, curv, inBounds, m_headingProfile.evaluate(u).angle);
    m_inspectorMarker->setVisible(true);
}

void FieldScene::hideInspectorMarker() {
    if (m_inspectorMarker) {
        m_inspectorMarker->setVisible(false);
    }
}



void FieldScene::mousePressEvent(QGraphicsSceneMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        QPointF scenePt = event->scenePos();
        Vec2 fieldPt = FieldTransform::sceneToField(Vec2(scenePt.x(), scenePt.y()));

        // Check if clicked near a control point handle
        QGraphicsItem* item = itemAt(scenePt, QTransform());
        if (auto* cpItem = dynamic_cast<ControlPointItem*>(item)) {
            emit controlPointSelected(cpItem->pointIndex());
        } else {
            // Check if clicked near active curve
            const auto* sp = m_doc.activeSpline();
            if (sp && sp->path.spline.isValid()) {
                double nearestU = sp->path.spline.findClosestParameter(fieldPt, 100);
                Vec2 curvePt = sp->path.spline.evaluate(nearestU);
                if (curvePt.distanceTo(fieldPt) < 6.0) { // within 6 inches of curve
                    emit curveClicked(nearestU);
                }
            }
        }
    }
    QGraphicsScene::mousePressEvent(event);
}

void FieldScene::mouseMoveEvent(QGraphicsSceneMouseEvent* event) {
    QPointF scenePt = event->scenePos();
    Vec2 fieldPt = FieldTransform::sceneToField(Vec2(scenePt.x(), scenePt.y()));
    emit cursorFieldPositionChanged(fieldPt);

    QGraphicsScene::mouseMoveEvent(event);
}

} // namespace cnubs
