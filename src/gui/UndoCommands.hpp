#pragma once

#include <QUndoCommand>
#include "../core/SplineDocument.hpp"
#include <functional>

namespace cnubs {

class MoveControlPointCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    MoveControlPointCommand(
        SplineDocument& doc,
        int splineIndex,
        int pointIndex,
        const Vec2& oldPos,
        const Vec2& newPos,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_pointIndex(pointIndex),
        m_oldPos(oldPos),
        m_newPos(newPos),
        m_callback(std::move(callback)) {
        setText(QString("Move Control Point %1").arg(pointIndex));
    }

    void undo() override {
        applyPos(m_oldPos);
    }

    void redo() override {
        applyPos(m_newPos);
    }

private:
    void applyPos(const Vec2& pos) {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            if (m_pointIndex >= 0 && m_pointIndex < static_cast<int>(pts.size())) {
                pts[m_pointIndex] = pos;
                sp.spline.setControlPoints(pts);
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

    SplineDocument& m_doc;
    int m_splineIndex;
    int m_pointIndex;
    Vec2 m_oldPos;
    Vec2 m_newPos;
    UpdateCallback m_callback;
};

class SetPointCoordinateCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    SetPointCoordinateCommand(
        SplineDocument& doc,
        int splineIndex,
        int pointIndex,
        const Vec2& oldPos,
        const Vec2& newPos,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_pointIndex(pointIndex),
        m_oldPos(oldPos),
        m_newPos(newPos),
        m_callback(std::move(callback)) {
        setText(QString("Edit Point %1 Coordinates").arg(pointIndex));
    }

    void undo() override {
        applyPos(m_oldPos);
    }

    void redo() override {
        applyPos(m_newPos);
    }

private:
    void applyPos(const Vec2& pos) {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            if (m_pointIndex >= 0 && m_pointIndex < static_cast<int>(pts.size())) {
                pts[m_pointIndex] = pos;
                sp.spline.setControlPoints(pts);
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

    SplineDocument& m_doc;
    int m_splineIndex;
    int m_pointIndex;
    Vec2 m_oldPos;
    Vec2 m_newPos;
    UpdateCallback m_callback;
};

class SetKnotsCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    SetKnotsCommand(
        SplineDocument& doc,
        int splineIndex,
        std::vector<double> oldKnots,
        std::vector<double> newKnots,
        KnotMode oldMode,
        KnotMode newMode,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_oldKnots(std::move(oldKnots)),
        m_newKnots(std::move(newKnots)),
        m_oldMode(oldMode),
        m_newMode(newMode),
        m_callback(std::move(callback)) {
        setText("Edit Knot Vector");
    }

    void undo() override {
        apply(m_oldKnots, m_oldMode);
    }

    void redo() override {
        apply(m_newKnots, m_newMode);
    }

private:
    void apply(const std::vector<double>& knots, KnotMode mode) {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            sp.spline.setKnots(knots);
            sp.knotMode = mode;
            m_doc.setModified(true);
            if (m_callback) m_callback();
        }
    }

    SplineDocument& m_doc;
    int m_splineIndex;
    std::vector<double> m_oldKnots;
    std::vector<double> m_newKnots;
    KnotMode m_oldMode;
    KnotMode m_newMode;
    UpdateCallback m_callback;
};

class AddPointCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    AddPointCommand(
        SplineDocument& doc,
        int splineIndex,
        int insertIndex,
        const Vec2& point,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_insertIndex(insertIndex),
        m_point(point),
        m_callback(std::move(callback)) {
        setText(QString("Add Control Point %1").arg(insertIndex));
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            m_prevKnots = m_doc.splines()[m_splineIndex].spline.knots();
        }
    }

    void redo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            if (m_insertIndex >= 0 && m_insertIndex <= static_cast<int>(pts.size())) {
                pts.insert(pts.begin() + m_insertIndex, m_point);
                sp.spline.setControlPoints(pts);

                // Update knot vector according to knot mode
                if (sp.knotMode == KnotMode::ChordLength) {
                    sp.spline.setKnots(KnotGenerator::generateChordLength(pts));
                } else {
                    sp.spline.setKnots(KnotGenerator::generateOpenUniform(static_cast<int>(pts.size())));
                }
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

    void undo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            if (m_insertIndex >= 0 && m_insertIndex < static_cast<int>(pts.size())) {
                pts.erase(pts.begin() + m_insertIndex);
                sp.spline.setControlPoints(pts);
                sp.spline.setKnots(m_prevKnots);
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

private:
    SplineDocument& m_doc;
    int m_splineIndex;
    int m_insertIndex;
    Vec2 m_point;
    std::vector<double> m_prevKnots;
    UpdateCallback m_callback;
};

class DeletePointCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    DeletePointCommand(
        SplineDocument& doc,
        int splineIndex,
        int pointIndex,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_pointIndex(pointIndex),
        m_callback(std::move(callback)) {
        setText(QString("Delete Control Point %1").arg(pointIndex));
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            const auto& sp = m_doc.splines()[m_splineIndex];
            const auto& pts = sp.spline.controlPoints();
            if (m_pointIndex >= 0 && m_pointIndex < static_cast<int>(pts.size())) {
                m_removedPoint = pts[m_pointIndex];
                m_prevKnots = sp.spline.knots();
            }
        }
    }

    void redo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            if (pts.size() > 5 && m_pointIndex >= 0 && m_pointIndex < static_cast<int>(pts.size())) {
                pts.erase(pts.begin() + m_pointIndex);
                sp.spline.setControlPoints(pts);
                if (sp.knotMode == KnotMode::ChordLength) {
                    sp.spline.setKnots(KnotGenerator::generateChordLength(pts));
                } else {
                    sp.spline.setKnots(KnotGenerator::generateOpenUniform(static_cast<int>(pts.size())));
                }
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

    void undo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            auto pts = sp.spline.controlPoints();
            pts.insert(pts.begin() + m_pointIndex, m_removedPoint);
            sp.spline.setControlPoints(pts);
            sp.spline.setKnots(m_prevKnots);
            m_doc.setModified(true);
            if (m_callback) m_callback();
        }
    }

private:
    SplineDocument& m_doc;
    int m_splineIndex;
    int m_pointIndex;
    Vec2 m_removedPoint;
    std::vector<double> m_prevKnots;
    UpdateCallback m_callback;
};

class InsertKnotCommand : public QUndoCommand {
public:
    using UpdateCallback = std::function<void()>;

    InsertKnotCommand(
        SplineDocument& doc,
        int splineIndex,
        double u,
        UpdateCallback callback,
        QUndoCommand* parent = nullptr
    ) : QUndoCommand(parent),
        m_doc(doc),
        m_splineIndex(splineIndex),
        m_u(u),
        m_callback(std::move(callback)) {
        setText(QString("Insert Knot at u = %1").arg(u, 0, 'f', 4));
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            const auto& sp = m_doc.splines()[m_splineIndex];
            m_prevPoints = sp.spline.controlPoints();
            m_prevKnots = sp.spline.knots();
        }
    }

    void redo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            if (sp.spline.insertKnot(m_u)) {
                sp.knotMode = KnotMode::ManualNonUniform; // Preserve exact inserted knot
                m_doc.setModified(true);
                if (m_callback) m_callback();
            }
        }
    }

    void undo() override {
        if (m_splineIndex >= 0 && m_splineIndex < static_cast<int>(m_doc.splines().size())) {
            auto& sp = m_doc.splines()[m_splineIndex];
            sp.spline.setControlPoints(m_prevPoints);
            sp.spline.setKnots(m_prevKnots);
            m_doc.setModified(true);
            if (m_callback) m_callback();
        }
    }

private:
    SplineDocument& m_doc;
    int m_splineIndex;
    double m_u;
    std::vector<Vec2> m_prevPoints;
    std::vector<double> m_prevKnots;
    UpdateCallback m_callback;
};

} // namespace cnubs
