#pragma once

#include <QMainWindow>
#include <QUndoStack>
#include <QLabel>
#include <QCloseEvent>
#include <memory>
#include "../core/SplineDocument.hpp"
#include "FieldScene.hpp"
#include "FieldView.hpp"
#include "SplineListPanel.hpp"
#include "ControlPointPanel.hpp"
#include "KnotPanel.hpp"
#include "InspectorPanel.hpp"
#include "HeadingPanel.hpp"

namespace cnubs {

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

protected:
    void closeEvent(QCloseEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;

private slots:
    void onNewProject();
    void onOpenProject();
    void onSaveProject();
    void onSaveProjectAs();
    void onExport();
    void onAbout();
    void onMathReference();

    // Scene & Panel synchronization
    void onSplineListModified();
    void onActiveSplineChanged(int index);
    void onPointSelectionChanged(int index);
    void onSplineDataChanged();
    void onControlPointMoved(int splineIndex, int pointIndex, const Vec2& newPos, bool finished);
    void onCurveClicked(double u);
    void onInspectorParameterChanged(double u);
    void onCursorPositionChanged(const Vec2& fieldPt);
    void onZoomChanged(double zoomPercent);

private:
    void setupUi();
    void setupMenusAndToolbars();
    void setupDocks();
    void setupStatusBar();
    bool maybeSavePrompt();

    SplineDocument m_doc;
    std::unique_ptr<QUndoStack> m_undoStack;
    std::string m_currentFilePath;

    FieldScene* m_scene{nullptr};
    FieldView* m_view{nullptr};

    SplineListPanel* m_splineListPanel{nullptr};
    ControlPointPanel* m_controlPointPanel{nullptr};
    KnotPanel* m_knotPanel{nullptr};
    InspectorPanel* m_inspectorPanel{nullptr};
    HeadingPanel* m_headingPanel{nullptr};

    // Status bar widgets
    QLabel* m_statusCursor{nullptr};
    QLabel* m_statusZoom{nullptr};
    QLabel* m_statusValidity{nullptr};
};

} // namespace cnubs
