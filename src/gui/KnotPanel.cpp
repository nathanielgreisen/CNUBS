#include "KnotPanel.hpp"
#include "editor/motion/PathEditing.hpp"
#include "UndoCommands.hpp"
#include <QHeaderView>
#include <QMessageBox>

namespace cnubs {

KnotPanel::KnotPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent)
    : QWidget(parent), m_doc(doc), m_undoStack(undoStack) {
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setContentsMargins(6, 6, 6, 6);
    mainLayout->setSpacing(6);

    auto* titleLabel = new QLabel("<b>CNUBS Knot Vector</b>", this);
    mainLayout->addWidget(titleLabel);

    // Knot Mode Selector
    auto* modeLayout = new QHBoxLayout();
    modeLayout->addWidget(new QLabel("Mode:", this));
    m_comboMode = new QComboBox(this);
    m_comboMode->addItem("Manual Non-Uniform", static_cast<int>(KnotMode::ManualNonUniform));
    m_comboMode->addItem("Chord-Length Generated", static_cast<int>(KnotMode::ChordLength));
    m_comboMode->addItem("Open-Uniform Baseline", static_cast<int>(KnotMode::OpenUniform));
    modeLayout->addWidget(m_comboMode);
    mainLayout->addLayout(modeLayout);

    // Summary metadata
    m_lblDomain = new QLabel("Domain: [0.00, 1.00]", this);
    m_lblMultiplicity = new QLabel("Endpoint Multiplicity: 5 (Clamped C^0)", this);
    m_lblContinuity = new QLabel("Interior Knot Continuity: C^3", this);

    mainLayout->addWidget(m_lblDomain);
    mainLayout->addWidget(m_lblMultiplicity);
    mainLayout->addWidget(m_lblContinuity);

    // Validation Status Box
    m_lblValidationStatus = new QLabel("Status: Valid quartic CNUBS", this);
    m_lblValidationStatus->setStyleSheet("QLabel { background-color: #1b5e20; color: white; padding: 4px; border-radius: 3px; }");
    mainLayout->addWidget(m_lblValidationStatus);

    // Interior Knots Table
    auto* interiorLabel = new QLabel("<b>Interior Knots (Strictly Increasing):</b>", this);
    mainLayout->addWidget(interiorLabel);

    m_tableInterior = new QTableWidget(this);
    m_tableInterior->setColumnCount(2);
    m_tableInterior->setHorizontalHeaderLabels({"Knot", "Value"});
    m_tableInterior->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_tableInterior->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    mainLayout->addWidget(m_tableInterior);

    // Buttons
    auto* btnLayout = new QVBoxLayout();
    m_btnRecalcChord = new QPushButton("Recalculate Knots (Chord-Length)", this);
    m_btnOpenUniform = new QPushButton("Generate Open-Uniform Baseline", this);
    m_btnNormalize   = new QPushButton("Normalize Domain to [0, 1]", this);

    btnLayout->addWidget(m_btnRecalcChord);
    btnLayout->addWidget(m_btnOpenUniform);
    btnLayout->addWidget(m_btnNormalize);
    mainLayout->addLayout(btnLayout);

    connect(m_comboMode, qOverload<int>(&QComboBox::currentIndexChanged), this, &KnotPanel::onKnotModeChanged);
    connect(m_tableInterior, &QTableWidget::cellChanged, this, &KnotPanel::onKnotTableCellChanged);
    connect(m_btnRecalcChord, &QPushButton::clicked, this, &KnotPanel::onRecalculateChordLength);
    connect(m_btnOpenUniform, &QPushButton::clicked, this, &KnotPanel::onGenerateOpenUniform);
    connect(m_btnNormalize, &QPushButton::clicked, this, &KnotPanel::onNormalizeDomain);

    refreshKnots();
}

void KnotPanel::refreshKnots() {
    m_isUpdatingUI = true;
    m_tableInterior->setRowCount(0);

    const auto* sp = m_doc.activeSpline();
    if (!sp) {
        m_lblDomain->setText("Domain: -");
        m_lblValidationStatus->setText("No active spline");
        m_isUpdatingUI = false;
        return;
    }

    const auto& knots = sp->path.spline.knots();

    // Set Mode Combo
    int modeIdx = m_comboMode->findData(static_cast<int>(sp->knotMode));
    if (modeIdx >= 0) m_comboMode->setCurrentIndex(modeIdx);

    // Domain & Continuity
    m_lblDomain->setText(QString("Active Domain: [%1, %2]")
        .arg(sp->path.spline.domainMin(), 0, 'f', 4)
        .arg(sp->path.spline.domainMax(), 0, 'f', 4));

    int interiorCount = sp->path.spline.interiorKnotCount();
    m_lblContinuity->setText(QString("Interior Continuity: C^3 (%1 interior knots)").arg(interiorCount));

    // Validation Status
    auto valid = sp->path.spline.validate();
    if (valid.valid) {
        m_lblValidationStatus->setText("Status: Valid Quartic CNUBS (C^3 interior)");
        m_lblValidationStatus->setStyleSheet("QLabel { background-color: #2e7d32; color: white; padding: 4px; border-radius: 3px; }");
    } else {
        m_lblValidationStatus->setText(QString("Invalid: %1").arg(QString::fromStdString(valid.errorMessage)));
        m_lblValidationStatus->setStyleSheet("QLabel { background-color: #c62828; color: white; padding: 4px; border-radius: 3px; }");
    }

    // Populate interior knots
    if (interiorCount > 0 && knots.size() >= 10) {
        m_tableInterior->setRowCount(interiorCount);
        for (int i = 0; i < interiorCount; ++i) {
            int knotIdx = 5 + i;
            double val = knots[knotIdx];

            auto* itemIdx = new QTableWidgetItem(QString("u[%1]").arg(knotIdx));
            itemIdx->setTextAlignment(Qt::AlignCenter);
            itemIdx->setFlags(itemIdx->flags() & ~Qt::ItemIsEditable);

            auto* itemVal = new QTableWidgetItem(QString::number(val, 'f', 5));
            itemVal->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            if (sp->locked) itemVal->setFlags(itemVal->flags() & ~Qt::ItemIsEditable);

            m_tableInterior->setItem(i, 0, itemIdx);
            m_tableInterior->setItem(i, 1, itemVal);
        }
    }

    m_isUpdatingUI = false;
}

void KnotPanel::onKnotModeChanged(int index) {
    if (m_isUpdatingUI) return;
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    auto newMode = static_cast<KnotMode>(m_comboMode->itemData(index).toInt());
    if (newMode != sp->knotMode) {
        sp->knotMode = newMode;
        m_doc.setModified(true);
    }
}

void KnotPanel::onKnotTableCellChanged(int row, int column) {
    if (m_isUpdatingUI || column != 1) return;
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    auto knots = sp->path.spline.knots();
    int interiorCount = sp->path.spline.interiorKnotCount();
    if (row < 0 || row >= interiorCount) return;

    int knotIdx = 5 + row;
    bool ok = false;
    double newVal = m_tableInterior->item(row, column)->text().toDouble(&ok);

    if (!ok) {
        QMessageBox::warning(this, "Invalid Number", "Please enter a valid numeric value.");
        refreshKnots();
        return;
    }

    // Validate strictly increasing and inside domain
    double prevKnot = knots[knotIdx - 1];
    double nextKnot = knots[knotIdx + 1];

    auto edited = PathEditing::editInteriorKnot(sp->path.spline, row, newVal);
    if (!edited) {
        QMessageBox::warning(this, "Invalid Knot Value",
            QString("Interior knots must be strictly increasing!\nValue must be strictly between %1 and %2.")
            .arg(prevKnot, 0, 'f', 5).arg(nextKnot, 0, 'f', 5));
        refreshKnots();
        return;
    }

    auto oldKnots = knots;
    knots = std::move(*edited);

    if (m_undoStack) {
        m_undoStack->push(new SetKnotsCommand(
            m_doc, m_doc.activeSplineIndex(), oldKnots, knots,
            sp->knotMode, KnotMode::ManualNonUniform,
            [this]() { emit knotDataChanged(); }
        ));
    } else {
        sp->path.spline.setKnots(knots);
        sp->knotMode = KnotMode::ManualNonUniform;
        emit knotDataChanged();
    }
}

void KnotPanel::onRecalculateChordLength() {
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    const auto& pts = sp->path.spline.controlPoints();
    auto newKnots = KnotGenerator::generateChordLength(pts, sp->path.spline.domainMin(), sp->path.spline.domainMax());

    if (m_undoStack) {
        m_undoStack->push(new SetKnotsCommand(
            m_doc, m_doc.activeSplineIndex(), sp->path.spline.knots(), newKnots,
            sp->knotMode, KnotMode::ChordLength,
            [this]() { emit knotDataChanged(); }
        ));
    }
}

void KnotPanel::onGenerateOpenUniform() {
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    int n = sp->path.spline.pointCount();
    auto newKnots = KnotGenerator::generateOpenUniform(n, sp->path.spline.domainMin(), sp->path.spline.domainMax());

    if (m_undoStack) {
        m_undoStack->push(new SetKnotsCommand(
            m_doc, m_doc.activeSplineIndex(), sp->path.spline.knots(), newKnots,
            sp->knotMode, KnotMode::OpenUniform,
            [this]() { emit knotDataChanged(); }
        ));
    }
}

void KnotPanel::onNormalizeDomain() {
    auto* sp = m_doc.activeSpline();
    if (!sp) return;

    auto newKnots = KnotGenerator::normalizeToZeroOne(sp->path.spline.knots());

    if (m_undoStack) {
        m_undoStack->push(new SetKnotsCommand(
            m_doc, m_doc.activeSplineIndex(), sp->path.spline.knots(), newKnots,
            sp->knotMode, sp->knotMode,
            [this]() { emit knotDataChanged(); }
        ));
    }
}

} // namespace cnubs
