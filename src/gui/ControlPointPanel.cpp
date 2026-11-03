#include "ControlPointPanel.hpp"
#include "UndoCommands.hpp"
#include <QHeaderView>
#include <QInputDialog>
#include <QMessageBox>

namespace cnubs {

ControlPointPanel::ControlPointPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent)
    : QWidget(parent), m_doc(doc), m_undoStack(undoStack) {
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setContentsMargins(6, 6, 6, 6);
    mainLayout->setSpacing(6);

    auto* titleLabel = new QLabel("<b>Control Points</b>", this);
    mainLayout->addWidget(titleLabel);

    // Table
    m_table = new QTableWidget(this);
    m_table->setColumnCount(3);
    m_table->setHorizontalHeaderLabels({"Pt", "X (in)", "Y (in)"});
    m_table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    m_table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setSelectionMode(QAbstractItemView::SingleSelection);
    m_table->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked | QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed);
    m_table->setMinimumHeight(90);
    mainLayout->addWidget(m_table);

    // Coordinate editors
    auto* coordLayout = new QHBoxLayout();
    coordLayout->addWidget(new QLabel("Selected Point X:", this));
    m_spinX = new QDoubleSpinBox(this);
    m_spinX->setRange(-150.0, 150.0);
    m_spinX->setDecimals(3);
    m_spinX->setSingleStep(1.0);
    coordLayout->addWidget(m_spinX);

    coordLayout->addWidget(new QLabel("Y:", this));
    m_spinY = new QDoubleSpinBox(this);
    m_spinY->setRange(-150.0, 150.0);
    m_spinY->setDecimals(3);
    m_spinY->setSingleStep(1.0);
    coordLayout->addWidget(m_spinY);
    mainLayout->addLayout(coordLayout);

    // Point Buttons
    auto* btnLayout = new QHBoxLayout();
    m_btnAddPoint = new QPushButton("+ Add Point", this);
    m_btnInsertKnot = new QPushButton("Insert Knot (Boehm)", this);
    m_btnDeletePoint = new QPushButton("- Delete Point", this);

    btnLayout->addWidget(m_btnAddPoint);
    btnLayout->addWidget(m_btnInsertKnot);
    btnLayout->addWidget(m_btnDeletePoint);
    mainLayout->addLayout(btnLayout);

    // Snap and Constrain settings
    auto* snapLayout = new QHBoxLayout();
    snapLayout->addWidget(new QLabel("Snap:", this));
    m_comboSnap = new QComboBox(this);
    m_comboSnap->addItems({"No Snapping", "1 inch", "2 inches", "6 inches", "12 inches", "24 inches"});
    snapLayout->addWidget(m_comboSnap);

    m_chkConstrain = new QCheckBox("Constrain to Field (±72\")", this);
    snapLayout->addWidget(m_chkConstrain);
    mainLayout->addLayout(snapLayout);

    connect(m_table, &QTableWidget::itemSelectionChanged, this, &ControlPointPanel::onTableRowSelected);
    connect(m_table, &QTableWidget::cellChanged, this, &ControlPointPanel::onTableCellChanged);
    connect(m_spinX, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &ControlPointPanel::onSpinXChanged);
    connect(m_spinY, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &ControlPointPanel::onSpinYChanged);
    connect(m_btnAddPoint, &QPushButton::clicked, this, &ControlPointPanel::onAddShapePoint);
    connect(m_btnInsertKnot, &QPushButton::clicked, this, &ControlPointPanel::onInsertKnot);
    connect(m_btnDeletePoint, &QPushButton::clicked, this, &ControlPointPanel::onDeletePoint);
    connect(m_comboSnap, qOverload<int>(&QComboBox::currentIndexChanged), this, &ControlPointPanel::onSnapChanged);
    connect(m_chkConstrain, &QCheckBox::checkStateChanged, this, &ControlPointPanel::onConstrainChanged);

    refreshPoints();
}

void ControlPointPanel::refreshPoints() {
    m_isUpdatingUI = true;
    m_table->setRowCount(0);

    const auto* sp = m_doc.activeSpline();
    if (!sp) {
        m_spinX->setEnabled(false);
        m_spinY->setEnabled(false);
        m_btnAddPoint->setEnabled(false);
        m_btnInsertKnot->setEnabled(false);
        m_btnDeletePoint->setEnabled(false);
        m_isUpdatingUI = false;
        return;
    }

    const auto& pts = sp->path.spline.controlPoints();
    m_table->setRowCount(static_cast<int>(pts.size()));

    for (size_t i = 0; i < pts.size(); ++i) {
        auto* itemIdx = new QTableWidgetItem(QString("P%1").arg(i));
        itemIdx->setTextAlignment(Qt::AlignCenter);
        itemIdx->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);

        auto* itemX = new QTableWidgetItem(QString::number(pts[i].x, 'f', 2));
        itemX->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        itemX->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | (sp->locked ? Qt::NoItemFlags : Qt::ItemIsEditable));

        auto* itemY = new QTableWidgetItem(QString::number(pts[i].y, 'f', 2));
        itemY->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        itemY->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | (sp->locked ? Qt::NoItemFlags : Qt::ItemIsEditable));

        m_table->setItem(static_cast<int>(i), 0, itemIdx);
        m_table->setItem(static_cast<int>(i), 1, itemX);
        m_table->setItem(static_cast<int>(i), 2, itemY);
    }

    m_btnAddPoint->setEnabled(!sp->locked);
    m_btnInsertKnot->setEnabled(!sp->locked && sp->path.spline.isValid());
    m_btnDeletePoint->setEnabled(!sp->locked && pts.size() > 5);

    if (m_selectedPointIndex >= 0 && m_selectedPointIndex < static_cast<int>(pts.size())) {
        m_table->selectRow(m_selectedPointIndex);
        m_spinX->setEnabled(!sp->locked);
        m_spinY->setEnabled(!sp->locked);
        m_spinX->setValue(pts[m_selectedPointIndex].x);
        m_spinY->setValue(pts[m_selectedPointIndex].y);
    } else {
        m_spinX->setEnabled(false);
        m_spinY->setEnabled(false);
    }

    m_isUpdatingUI = false;
}

void ControlPointPanel::selectPoint(int index) {
    if (m_selectedPointIndex == index) return;
    m_selectedPointIndex = index;
    if (index >= 0 && index < m_table->rowCount()) {
        m_table->selectRow(index);
    } else {
        m_table->clearSelection();
    }
}

void ControlPointPanel::onTableRowSelected() {
    if (m_isUpdatingUI) return;
    int row = m_table->currentRow();
    m_selectedPointIndex = row;

    const auto* sp = m_doc.activeSpline();
    if (sp && row >= 0 && row < static_cast<int>(sp->path.spline.controlPoints().size())) {
        const auto& pt = sp->path.spline.controlPoints()[row];
        m_isUpdatingUI = true;
        m_spinX->setEnabled(!sp->locked);
        m_spinY->setEnabled(!sp->locked);
        m_spinX->setValue(pt.x);
        m_spinY->setValue(pt.y);
        m_isUpdatingUI = false;
        emit pointSelectionChanged(row);
    }
}

void ControlPointPanel::onTableCellChanged(int row, int column) {
    if (m_isUpdatingUI) return;
    if (column != 1 && column != 2) return;
    auto* sp = m_doc.activeSpline();
    if (!sp || sp->locked) return;
    auto pts = sp->path.spline.controlPoints();
    if (row < 0 || row >= static_cast<int>(pts.size())) return;

    auto* item = m_table->item(row, column);
    if (!item) return;

    bool ok = false;
    double val = item->text().toDouble(&ok);
    if (!ok) {
        // Revert to old value
        m_isUpdatingUI = true;
        item->setText(QString::number(column == 1 ? pts[row].x : pts[row].y, 'f', 2));
        m_isUpdatingUI = false;
        return;
    }

    Vec2 oldPos = pts[row];
    Vec2 newPos = oldPos;
    if (column == 1) {
        newPos.x = val;
    } else {
        newPos.y = val;
    }

    if (newPos.x == oldPos.x && newPos.y == oldPos.y) return;

    if (m_undoStack) {
        m_undoStack->push(new SetPointCoordinateCommand(
            m_doc, m_doc.activeSplineIndex(), row, oldPos, newPos,
            [this]() { emit splineDataChanged(); }
        ));
    } else {
        pts[row] = newPos;
        sp->path.spline.setControlPoints(pts);
        emit splineDataChanged();
    }

    // Also update spin boxes if this row is selected
    if (m_selectedPointIndex == row) {
        m_isUpdatingUI = true;
        m_spinX->setValue(newPos.x);
        m_spinY->setValue(newPos.y);
        m_isUpdatingUI = false;
    }
}

void ControlPointPanel::onSpinXChanged(double val) {
    if (m_isUpdatingUI) return;
    auto* sp = m_doc.activeSpline();
    if (!sp || m_selectedPointIndex < 0) return;

    auto pts = sp->path.spline.controlPoints();
    if (m_selectedPointIndex < static_cast<int>(pts.size())) {
        Vec2 oldPos = pts[m_selectedPointIndex];
        Vec2 newPos(val, oldPos.y);
        if (m_undoStack) {
            m_undoStack->push(new SetPointCoordinateCommand(
                m_doc, m_doc.activeSplineIndex(), m_selectedPointIndex, oldPos, newPos,
                [this]() { emit splineDataChanged(); }
            ));
        } else {
            pts[m_selectedPointIndex] = newPos;
            sp->path.spline.setControlPoints(pts);
            emit splineDataChanged();
        }
    }
}

void ControlPointPanel::onSpinYChanged(double val) {
    if (m_isUpdatingUI) return;
    auto* sp = m_doc.activeSpline();
    if (!sp || m_selectedPointIndex < 0) return;

    auto pts = sp->path.spline.controlPoints();
    if (m_selectedPointIndex < static_cast<int>(pts.size())) {
        Vec2 oldPos = pts[m_selectedPointIndex];
        Vec2 newPos(oldPos.x, val);
        if (m_undoStack) {
            m_undoStack->push(new SetPointCoordinateCommand(
                m_doc, m_doc.activeSplineIndex(), m_selectedPointIndex, oldPos, newPos,
                [this]() { emit splineDataChanged(); }
            ));
        } else {
            pts[m_selectedPointIndex] = newPos;
            sp->path.spline.setControlPoints(pts);
            emit splineDataChanged();
        }
    }
}

void ControlPointPanel::onAddShapePoint() {
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    const auto& pts = sp->path.spline.controlPoints();
    Vec2 newPt(0.0, 0.0);
    int insertIdx = static_cast<int>(pts.size());

    if (m_selectedPointIndex >= 0 && m_selectedPointIndex < static_cast<int>(pts.size()) - 1) {
        insertIdx = m_selectedPointIndex + 1;
        newPt = (pts[m_selectedPointIndex] + pts[insertIdx]) * 0.5;
    } else if (!pts.empty()) {
        newPt = pts.back() + Vec2(12.0, 0.0);
    }

    if (m_undoStack) {
        m_undoStack->push(new AddPointCommand(
            m_doc, m_doc.activeSplineIndex(), insertIdx, newPt,
            [this]() { emit splineDataChanged(); }
        ));
    }
}

void ControlPointPanel::onInsertKnot() {
    auto* sp = m_doc.activeSpline();
    if (!sp || !sp->path.spline.isValid()) return;

    double uMin = sp->path.spline.domainMin();
    double uMax = sp->path.spline.domainMax();
    double defaultU = (uMin + uMax) * 0.5;

    bool ok = false;
    double u = QInputDialog::getDouble(this, "Insert Knot (Boehm)",
                                       QString("Enter knot parameter u to insert (%1 < u < %2):")
                                       .arg(uMin, 0, 'f', 2).arg(uMax, 0, 'f', 2),
                                       defaultU, uMin + 0.001, uMax - 0.001, 4, &ok);
    if (ok) {
        if (m_undoStack) {
            m_undoStack->push(new InsertKnotCommand(
                m_doc, m_doc.activeSplineIndex(), u,
                [this]() { emit splineDataChanged(); }
            ));
        }
    }
}

void ControlPointPanel::onDeletePoint() {
    auto* sp = m_doc.activeSpline();
    if (!sp || sp->path.spline.pointCount() <= 5 || m_selectedPointIndex < 0) {
        QMessageBox::warning(this, "Cannot Delete Point",
                             "A quartic CNUBS requires at least 5 control points.");
        return;
    }

    if (m_undoStack) {
        m_undoStack->push(new DeletePointCommand(
            m_doc, m_doc.activeSplineIndex(), m_selectedPointIndex,
            [this]() { emit splineDataChanged(); }
        ));
    }
}

void ControlPointPanel::onSnapChanged(int index) {
    static const double snapValues[] = {0.0, 1.0, 2.0, 6.0, 12.0, 24.0};
    if (index >= 0 && index < 6) {
        emit snapIntervalChanged(snapValues[index]);
    }
}

void ControlPointPanel::onConstrainChanged(Qt::CheckState state) {
    emit constrainToFieldChanged(state == Qt::Checked);
}

} // namespace cnubs
