#include "MainWindow.hpp"
#include "ExportDialog.hpp"
#include "UndoCommands.hpp"
#include "editor/ProjectSerializer.hpp"

#include <QMenuBar>
#include <QToolBar>
#include <QStatusBar>
#include <QDockWidget>
#include <QScrollArea>
#include <QScreen>
#include <QFileDialog>
#include <QMessageBox>
#include <QKeySequence>
#include <QApplication>
#include <QSplitter>
#include <QTabWidget>

namespace cnubs {

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), m_undoStack(std::make_unique<QUndoStack>(this)) {
    setupUi();
    setupMenusAndToolbars();
    setupDocks();
    setupStatusBar();

    setWindowTitle("CNUBS Path Editor - [Untitled Robot Path]");

    // Responsive window sizing reading current screen bounds
    QScreen* screen = QGuiApplication::primaryScreen();
    if (screen) {
        QRect avail = screen->availableGeometry();
        int targetW = std::clamp(static_cast<int>(avail.width() * 0.90), 960, 1380);
        int targetH = std::clamp(static_cast<int>(avail.height() * 0.86), 560, 800);
        targetW = std::min(targetW, avail.width() - 40);
        targetH = std::min(targetH, avail.height() - 70);
        resize(targetW, targetH);
        move(avail.x() + (avail.width() - targetW) / 2,
             avail.y() + (avail.height() - targetH) / 2);
    } else {
        resize(1180, 720);
    }

    // Initial scene and panel population
    m_scene->rebuildScene();
    m_splineListPanel->refreshList();
    m_controlPointPanel->refreshPoints();
    m_knotPanel->refreshKnots();
    m_headingPanel->refreshHeading();
    m_inspectorPanel->refreshInspector();
}

MainWindow::~MainWindow() = default;

void MainWindow::setupUi() {
    m_scene = new FieldScene(m_doc, this);
    m_view = new FieldView(this);
    m_view->setScene(m_scene);
    setCentralWidget(m_view);

    connect(m_scene, &FieldScene::controlPointMoved, this, &MainWindow::onControlPointMoved);
    connect(m_scene, &FieldScene::controlPointSelected, this, &MainWindow::onPointSelectionChanged);
    connect(m_scene, &FieldScene::curveClicked, this, &MainWindow::onCurveClicked);
    connect(m_scene, &FieldScene::cursorFieldPositionChanged, this, &MainWindow::onCursorPositionChanged);
    connect(m_view, &FieldView::zoomChanged, this, &MainWindow::onZoomChanged);
}

void MainWindow::setupMenusAndToolbars() {
    auto* tb = addToolBar("Main Operations");
    tb->setMovable(false);

    // File Menu
    auto* fileMenu = menuBar()->addMenu("&File");

    auto* actNew = fileMenu->addAction("&New Project", QKeySequence::New, this, &MainWindow::onNewProject);
    auto* actOpen = fileMenu->addAction("&Open Project...", QKeySequence::Open, this, &MainWindow::onOpenProject);
    auto* actSave = fileMenu->addAction("&Save", QKeySequence::Save, this, &MainWindow::onSaveProject);
    fileMenu->addAction("Save &As...", QKeySequence::SaveAs, this, &MainWindow::onSaveProjectAs);
    fileMenu->addSeparator();
    auto* actExport = fileMenu->addAction("&Export Trajectory...", QKeySequence(Qt::CTRL | Qt::Key_E), this, &MainWindow::onExport);
    fileMenu->addSeparator();
    fileMenu->addAction("E&xit", QKeySequence::Quit, this, &QWidget::close);

    // Add to toolbar
    tb->addAction(actNew);
    tb->addAction(actOpen);
    tb->addAction(actSave);
    tb->addSeparator();

    // Edit Menu
    auto* editMenu = menuBar()->addMenu("&Edit");
    QAction* undoAct = m_undoStack->createUndoAction(this, "&Undo");
    undoAct->setShortcut(QKeySequence::Undo);
    QAction* redoAct = m_undoStack->createRedoAction(this, "&Redo");
    redoAct->setShortcut(QKeySequence::Redo);

    editMenu->addAction(undoAct);
    editMenu->addAction(redoAct);
    tb->addAction(undoAct);
    tb->addAction(redoAct);
    tb->addSeparator();

    // View Menu
    auto* viewMenu = menuBar()->addMenu("&View");
    auto* actFit = viewMenu->addAction("&Fit Field to Window", QKeySequence(Qt::Key_F), m_view, &FieldView::fitField);
    viewMenu->addAction("&Reset Zoom", m_view, &FieldView::resetZoom);
    tb->addAction(actFit);
    tb->addAction(actExport);

    // Help Menu
    auto* helpMenu = menuBar()->addMenu("&Help");
    helpMenu->addAction("&About CNUBS Path Editor", this, &MainWindow::onAbout);
    helpMenu->addAction("CNUBS &Mathematics Guide", this, &MainWindow::onMathReference);
}

void MainWindow::setupDocks() {
    setCorner(Qt::TopLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::TopRightCorner, Qt::RightDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    auto makeScrollableDock = [](QWidget* content) -> QScrollArea* {
        auto* scroll = new QScrollArea();
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scroll->setWidget(content);
        return scroll;
    };

    // 1. Spline List Dock (Left)
    auto* dockSplines = new QDockWidget("Trajectories", this);
    dockSplines->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    m_splineListPanel = new SplineListPanel(m_doc, this);
    dockSplines->setWidget(makeScrollableDock(m_splineListPanel));
    addDockWidget(Qt::LeftDockWidgetArea, dockSplines);

    connect(m_splineListPanel, &SplineListPanel::activeSplineChanged, this, &MainWindow::onActiveSplineChanged);
    connect(m_splineListPanel, &SplineListPanel::splineListModified, this, &MainWindow::onSplineListModified);

    // 2. Right Dock: Unified Splitter containing Control Points, Knots, and Inspector
    auto* dockRight = new QDockWidget("Spline Inspector & Controls", this);
    dockRight->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);

    auto* rightSplitter = new QSplitter(Qt::Vertical, dockRight);
    rightSplitter->setChildrenCollapsible(false);
    rightSplitter->setHandleWidth(6);
    rightSplitter->setStyleSheet(
        "QSplitter::handle:vertical {"
        "    height: 6px;"
        "    background-color: #484848;"
        "    margin: 1px 2px;"
        "    border-radius: 2px;"
        "}"
        "QSplitter::handle:vertical:hover {"
        "    background-color: #2196F3;"
        "}"
    );

    // Control Points
    m_controlPointPanel = new ControlPointPanel(m_doc, m_undoStack.get(), rightSplitter);
    rightSplitter->addWidget(makeScrollableDock(m_controlPointPanel));

    // Share the existing middle pane to keep the field and inspector layout intact.
    auto* pathTabs = new QTabWidget(rightSplitter);
    m_knotPanel = new KnotPanel(m_doc, m_undoStack.get(), pathTabs);
    pathTabs->addTab(makeScrollableDock(m_knotPanel), "Knots");
    m_headingPanel = new HeadingPanel(m_doc, m_undoStack.get(), pathTabs);
    pathTabs->addTab(makeScrollableDock(m_headingPanel), "Heading");
    rightSplitter->addWidget(pathTabs);

    // Inspector & Kinematics
    m_inspectorPanel = new InspectorPanel(m_doc, rightSplitter);
    rightSplitter->addWidget(makeScrollableDock(m_inspectorPanel));

    // Proportional initial heights
    rightSplitter->setSizes({260, 200, 240});

    dockRight->setWidget(rightSplitter);
    addDockWidget(Qt::RightDockWidgetArea, dockRight);

    connect(m_controlPointPanel, &ControlPointPanel::pointSelectionChanged, this, &MainWindow::onPointSelectionChanged);
    connect(m_controlPointPanel, &ControlPointPanel::splineDataChanged, this, &MainWindow::onSplineDataChanged);
    connect(m_controlPointPanel, &ControlPointPanel::snapIntervalChanged, m_scene, &FieldScene::setSnapInterval);
    connect(m_controlPointPanel, &ControlPointPanel::constrainToFieldChanged, m_scene, &FieldScene::setConstrainToField);
    connect(m_knotPanel, &KnotPanel::knotDataChanged, this, &MainWindow::onSplineDataChanged);
    connect(m_inspectorPanel, &InspectorPanel::inspectorParameterChanged, this, &MainWindow::onInspectorParameterChanged);
    connect(m_headingPanel, &HeadingPanel::inspectParameter, this, &MainWindow::onCurveClicked);
    connect(m_headingPanel, &HeadingPanel::headingDataChanged, this, [this] {
        m_inspectorPanel->stopPlayback();
        m_scene->updateActiveSplineCurve();
        m_inspectorPanel->refreshInspector();
        m_scene->updateInspector(m_inspectorPanel->currentParameter());
    });
}

void MainWindow::setupStatusBar() {
    auto* bar = statusBar();

    m_statusCursor = new QLabel("Cursor: (0.00, 0.00) in", this);
    m_statusZoom = new QLabel("Zoom: 100%", this);
    m_statusValidity = new QLabel("Quartic CNUBS: Valid", this);

    m_statusCursor->setMinimumWidth(180);
    m_statusZoom->setMinimumWidth(100);

    bar->addPermanentWidget(m_statusValidity);
    bar->addPermanentWidget(m_statusZoom);
    bar->addPermanentWidget(m_statusCursor);
}

bool MainWindow::maybeSavePrompt() {
    if (!m_doc.isModified()) return true;

    auto res = QMessageBox::warning(
        this,
        "Unsaved Changes",
        "The current robot trajectory project has unsaved changes.\nDo you want to save before continuing?",
        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel
    );

    if (res == QMessageBox::Save) {
        onSaveProject();
        return !m_doc.isModified();
    }
    return (res != QMessageBox::Cancel);
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (maybeSavePrompt()) {
        event->accept();
    } else {
        event->ignore();
    }
}

void MainWindow::resizeEvent(QResizeEvent* event) {
    QMainWindow::resizeEvent(event);
    if (m_view) {
        m_view->fitField();
    }
}

void MainWindow::showEvent(QShowEvent* event) {
    QMainWindow::showEvent(event);
    if (m_view) {
        m_view->fitField();
    }
}

void MainWindow::onNewProject() {
    if (!maybeSavePrompt()) return;

    m_doc.resetToDefault();
    m_undoStack->clear();
    m_currentFilePath.clear();
    setWindowTitle("CNUBS Path Editor - [Untitled Robot Path]");

    m_scene->rebuildScene();
    m_splineListPanel->refreshList();
    m_controlPointPanel->refreshPoints();
    m_knotPanel->refreshKnots();
    m_headingPanel->refreshHeading();
    m_inspectorPanel->refreshInspector();
}

void MainWindow::onOpenProject() {
    if (!maybeSavePrompt()) return;

    QString path = QFileDialog::getOpenFileName(this, "Open Robot Trajectory Project", "", "CNUBS Project Files (*.json);;All Files (*)");
    if (path.isEmpty()) return;

    std::string err;
    if (ProjectSerializer::loadFromFile(path.toStdString(), m_doc, err)) {
        m_undoStack->clear();
        m_currentFilePath = path.toStdString();
        setWindowTitle(QString("CNUBS Path Editor - [%1]").arg(path));

        m_scene->rebuildScene();
        m_splineListPanel->refreshList();
        m_controlPointPanel->refreshPoints();
        m_knotPanel->refreshKnots();
        m_headingPanel->refreshHeading();
        m_inspectorPanel->refreshInspector();
    } else {
        QMessageBox::critical(this, "Failed to Open Project", QString::fromStdString(err));
    }
}

void MainWindow::onSaveProject() {
    if (m_currentFilePath.empty()) {
        onSaveProjectAs();
        return;
    }

    std::string err;
    if (ProjectSerializer::saveToFile(m_currentFilePath, m_doc, err)) {
        m_doc.setModified(false);
        statusBar()->showMessage("Project saved successfully.", 3000);
    } else {
        QMessageBox::critical(this, "Failed to Save Project", QString::fromStdString(err));
    }
}

void MainWindow::onSaveProjectAs() {
    QString path = QFileDialog::getSaveFileName(this, "Save Robot Trajectory Project", "robot_path.json", "CNUBS Project Files (*.json);;All Files (*)");
    if (path.isEmpty()) return;

    std::string err;
    if (ProjectSerializer::saveToFile(path.toStdString(), m_doc, err)) {
        m_currentFilePath = path.toStdString();
        m_doc.setModified(false);
        setWindowTitle(QString("CNUBS Path Editor - [%1]").arg(path));
        statusBar()->showMessage("Project saved successfully.", 3000);
    } else {
        QMessageBox::critical(this, "Failed to Save Project", QString::fromStdString(err));
    }
}

void MainWindow::onExport() {
    ExportDialog dlg(m_doc, this);
    dlg.exec();
}

void MainWindow::onAbout() {
    QMessageBox::about(
        this,
        "About CNUBS Path Editor",
        "<h3>CNUBS Path Editor</h3>"
        "<p>Professional engineering and debugging tool for designing quartic "
        "Clamped Non-Uniform Basis Spline (CNUBS) paths for holonomic X-drive robots.</p>"
        "<p><b>Degree:</b> p = 4<br>"
        "<b>Continuity:</b> C³ with simple interior knots<br>"
        "<b>Domain:</b> 12 ft x 12 ft field (144\" x 144\")<br>"
        "<b>Architecture:</b> Pure C++20 numerical core with Qt 6 Widgets.</p>"
    );
}

void MainWindow::onMathReference() {
    QMessageBox::information(
        this,
        "CNUBS Mathematics Reference",
        "<h3>Quartic CNUBS Mathematical Specifications</h3>"
        "<p><b>Definition:</b> C(u) = Σ N_{i,4}(u) P_i, where p = 4.</p>"
        "<p><b>Knot Count:</b> M = N + p + 1 = N + 5.</p>"
        "<p><b>Clamping:</b> Endpoint knot multiplicity is p + 1 = 5:<br>"
        "[0, 0, 0, 0, 0, v_1, ..., v_{N-5}, 1, 1, 1, 1, 1].</p>"
        "<p><b>Exact Interpolation:</b> C(0) = P_0 and C(1) = P_{N-1}.</p>"
        "<p><b>Signed Planar Curvature:</b><br>"
        "κ(u) = (x'y'' - y'x'') / (x'² + y'²)^(3/2)</p>"
        "<p><b>Knot Insertion:</b> Boehm's algorithm preserves exact geometry while "
        "inserting an interior knot.</p>"
    );
}

void MainWindow::onSplineListModified() {
    m_inspectorPanel->stopPlayback();
    m_scene->hideInspectorMarker();
    m_scene->rebuildScene();
    m_controlPointPanel->refreshPoints();
    m_knotPanel->refreshKnots();
    m_headingPanel->refreshHeading();
    m_inspectorPanel->refreshInspector();
}

void MainWindow::onActiveSplineChanged(int) {
    m_inspectorPanel->stopPlayback();
    m_scene->hideInspectorMarker();
    m_scene->rebuildScene();
    m_controlPointPanel->refreshPoints();
    m_knotPanel->refreshKnots();
    m_headingPanel->refreshHeading();
    m_inspectorPanel->refreshInspector();
}

void MainWindow::onPointSelectionChanged(int index) {
    m_controlPointPanel->selectPoint(index);
    m_scene->setSelectedPointIndex(index);
}

void MainWindow::onSplineDataChanged() {
    m_inspectorPanel->stopPlayback();
    m_scene->hideInspectorMarker();
    m_scene->updateActiveSplineCurve();
    m_controlPointPanel->refreshPoints();
    m_knotPanel->refreshKnots();
    m_headingPanel->refreshHeading();
    m_inspectorPanel->refreshInspector();
}

void MainWindow::onControlPointMoved(int splineIndex, int pointIndex, const Vec2& newPos, bool finished) {
    if (splineIndex >= 0 && splineIndex < static_cast<int>(m_doc.splines().size())) {
        auto& sp = m_doc.splines()[splineIndex];
        auto pts = sp.path.spline.controlPoints();
        if (pointIndex >= 0 && pointIndex < static_cast<int>(pts.size())) {
            Vec2 oldPos = pts[pointIndex];
            pts[pointIndex] = newPos;
            sp.path.spline.setControlPoints(pts);

            // Hide the inspector arrow and stop playback when control points move
            m_inspectorPanel->stopPlayback();
            m_scene->hideInspectorMarker();

            // Live curve update
            m_scene->updateActiveSplineCurve();
            m_controlPointPanel->refreshPoints();
            m_inspectorPanel->refreshInspector();
            m_headingPanel->refreshHeading();

            if (finished) {
                // Record undo command only when dragging finishes!
                m_undoStack->push(new MoveControlPointCommand(
                    m_doc, splineIndex, pointIndex, oldPos, newPos,
                    [this]() { onSplineDataChanged(); }
                ));
            }
        }
    }
}

void MainWindow::onCurveClicked(double u) {
    m_inspectorPanel->setParameter(u);
    m_scene->updateInspector(u);
    m_headingPanel->setCurrentParameter(u);
}

void MainWindow::onInspectorParameterChanged(double u) {
    m_scene->updateInspector(u);
    m_headingPanel->setCurrentParameter(u);
}

void MainWindow::onCursorPositionChanged(const Vec2& fieldPt) {
    m_statusCursor->setText(QString("Cursor: (%1, %2) in")
        .arg(fieldPt.x, 0, 'f', 2).arg(fieldPt.y, 0, 'f', 2));
}

void MainWindow::onZoomChanged(double zoomPercent) {
    m_statusZoom->setText(QString("Zoom: %1%").arg(static_cast<int>(zoomPercent)));
}

} // namespace cnubs
