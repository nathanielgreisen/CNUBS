#include "HeadingPanel.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QHeaderView>
#include <QSignalBlocker>
#include <numbers>

namespace cnubs {
namespace {
class SetHeadingCommand : public QUndoCommand {
public:
    SetHeadingCommand(SplineDocument& doc, std::string id, HeadingPlan before, HeadingPlan after,
                      std::function<void()> update)
        : m_doc(doc), m_id(std::move(id)), m_before(std::move(before)),
          m_after(std::move(after)), m_update(std::move(update)) { setText("Edit Heading Sections"); }
    void undo() override { apply(m_before); }
    void redo() override { apply(m_after); }
private:
    void apply(const HeadingPlan& plan) {
        if (auto* sp = m_doc.findSplineById(m_id)) {
            sp->headingPlan = plan;
            m_doc.setModified(true);
            m_update();
        }
    }
    SplineDocument& m_doc;
    std::string m_id;
    HeadingPlan m_before, m_after;
    std::function<void()> m_update;
};

QDoubleSpinBox* spin(QWidget* parent, const char* name, double low, double high, int decimals,
                     const QString& suffix = {}) {
    auto* box = new QDoubleSpinBox(parent);
    box->setObjectName(name);
    box->setRange(low, high);
    box->setDecimals(decimals);
    box->setSingleStep(decimals == 4 ? 0.01 : 1.0);
    box->setSuffix(suffix);
    box->setKeyboardTracking(false);
    return box;
}
QWidget* formRow(QWidget* parent, const QString& label, QWidget* field) {
    auto* row = new QWidget(parent);
    auto* layout = new QFormLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addRow(label, field);
    return row;
}
}

HeadingPanel::HeadingPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent)
    : QWidget(parent), m_doc(doc), m_undoStack(undoStack) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(5);
    layout->addWidget(new QLabel("<b>Heading Sections</b>", this));
    m_table = new QTableWidget(0, 3, this);
    m_table->setObjectName("headingSections");
    m_table->setHorizontalHeaderLabels({"From u", "To u", "Mode"});
    m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    m_table->verticalHeader()->hide();
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setSelectionMode(QAbstractItemView::SingleSelection);
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_table->setMinimumHeight(60);
    m_table->setMaximumHeight(110);
    layout->addWidget(m_table);

    auto* splitRow = new QHBoxLayout;
    splitRow->addWidget(new QLabel("Split at u:", this));
    m_splitU = spin(this, "headingSplitU", 0.0001, 0.9999, 4);
    m_splitU->setValue(0.5);
    splitRow->addWidget(m_splitU);
    m_split = new QPushButton("Split", this);
    m_split->setObjectName("splitHeadingSection");
    m_split->setToolTip("Split the section containing this u value. Then choose its heading mode.");
    m_remove = new QPushButton("Remove", this);
    m_remove->setObjectName("removeHeadingSection");
    splitRow->addWidget(m_split);
    splitRow->addWidget(m_remove);
    layout->addLayout(splitRow);

    auto* form = new QFormLayout;
    m_endU = spin(this, "headingEndU", 0.0001, 1, 4);
    form->addRow("Section ends at u:", m_endU);
    m_mode = new QComboBox(this);
    m_mode->setObjectName("headingMode");
    for (auto mode : {HeadingMode::Constant, HeadingMode::Tangent, HeadingMode::Linear, HeadingMode::Lock})
        m_mode->addItem(headingModeName(mode), static_cast<int>(mode));
    form->addRow("Heading mode:", m_mode);
    layout->addLayout(form);

    m_initial = spin(this, "initialHeading", -180, 180, 2, " deg");
    m_initialRow = formRow(this, "Initial heading:", m_initial);
    layout->addWidget(m_initialRow);
    m_inherited = new QLabel(this);
    m_inherited->setWordWrap(true);
    layout->addWidget(m_inherited);
    m_endHeading = spin(this, "linearEndHeading", -180, 180, 2, " deg");
    m_linearRow = formRow(this, "End heading:", m_endHeading);
    layout->addWidget(m_linearRow);
    m_offset = spin(this, "tangentOffset", -180, 180, 2, " deg");
    m_offsetRow = formRow(this, "Tangent offset:", m_offset);
    layout->addWidget(m_offsetRow);

    m_targetRow = new QWidget(this);
    auto* targetLayout = new QHBoxLayout(m_targetRow);
    targetLayout->setContentsMargins(0, 0, 0, 0);
    targetLayout->addWidget(new QLabel("Target X:", this));
    m_targetX = spin(this, "headingTargetX", -10000, 10000, 2, " in");
    targetLayout->addWidget(m_targetX);
    targetLayout->addWidget(new QLabel("Y:", this));
    m_targetY = spin(this, "headingTargetY", -10000, 10000, 2, " in");
    targetLayout->addWidget(m_targetY);
    layout->addWidget(m_targetRow);

    m_help = new QLabel(this);
    m_help->setWordWrap(true);
    layout->addWidget(m_help);
    m_status = new QLabel(this);
    m_status->setObjectName("headingStatus");
    m_status->setWordWrap(true);
    layout->addWidget(m_status);
    layout->addStretch();

    connect(m_table, &QTableWidget::currentCellChanged, this, [this] { refreshDetails(); });
    connect(m_table, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
        if (const auto* sp = m_doc.activeSpline()) {
            const auto& sections = sp->headingPlan.sections;
            if (row >= 0 && row < static_cast<int>(sections.size()))
                emit inspectParameter(row == 0 ? sp->spline.domainMin() : sections[row-1].endU);
        }
    });
    connect(m_mode, &QComboBox::currentIndexChanged, this, &HeadingPanel::commitDetails);
    for (auto* box : {m_endU, m_initial, m_endHeading, m_targetX, m_targetY, m_offset})
        connect(box, &QDoubleSpinBox::valueChanged, this, &HeadingPanel::commitDetails);
    connect(m_split, &QPushButton::clicked, this, &HeadingPanel::splitSection);
    connect(m_remove, &QPushButton::clicked, this, &HeadingPanel::removeSection);
    refreshHeading();
}

void HeadingPanel::setCurrentParameter(double u) {
    // Do not disturb a value being entered while playback advances.
    if (!m_splitU->hasFocus()) m_splitU->setValue(u);
}

void HeadingPanel::refreshHeading() {
    m_updating = true;
    const QSignalBlocker blocker(m_table);
    const auto* sp = m_doc.activeSpline();
    const int previousRow = m_table->currentRow();
    m_table->setRowCount(sp ? static_cast<int>(sp->headingPlan.sections.size()) : 0);
    if (sp) {
        double start = sp->spline.domainMin();
        for (int row = 0; row < m_table->rowCount(); ++row) {
            const auto& section = sp->headingPlan.sections[row];
            m_table->setItem(row, 0, new QTableWidgetItem(QString::number(start, 'f', 4)));
            m_table->setItem(row, 1, new QTableWidgetItem(QString::number(section.endU, 'f', 4)));
            m_table->setItem(row, 2, new QTableWidgetItem(headingModeName(section.mode)));
            start = section.endU;
        }
        if (m_table->rowCount()) m_table->selectRow(std::clamp(previousRow, 0, m_table->rowCount()-1));
        m_table->setFixedHeight(std::clamp(m_table->horizontalHeader()->height()
            + m_table->rowCount()*m_table->verticalHeader()->defaultSectionSize() + 4, 60, 110));
        m_splitU->setRange(sp->spline.domainMin()+0.0001, sp->spline.domainMax()-0.0001);
    }
    setEnabled(sp && !sp->locked && sp->spline.isValid());
    m_updating = false;
    refreshDetails();
}

void HeadingPanel::refreshDetails() {
    if (m_updating) return;
    const auto* sp = m_doc.activeSpline();
    const int row = m_table->currentRow();
    if (!sp || row < 0 || row >= static_cast<int>(sp->headingPlan.sections.size())) return;
    m_updating = true;
    const auto& sections = sp->headingPlan.sections;
    const auto& section = sections[row];
    const double start = row == 0 ? sp->spline.domainMin() : sections[row-1].endU;
    const bool last = row+1 == static_cast<int>(sections.size());
    m_endU->setRange(start + 0.0001, last ? sp->spline.domainMax() : sections[row+1].endU - 0.0001);
    m_endU->setValue(section.endU);
    m_endU->setEnabled(!last);
    m_mode->setCurrentIndex(m_mode->findData(static_cast<int>(section.mode)));
    m_initial->setValue(sp->headingPlan.initialHeadingDeg);
    m_endHeading->setValue(section.endHeadingDeg);
    m_targetX->setValue(section.target.x);
    m_targetY->setValue(section.target.y);
    m_offset->setValue(section.tangentOffsetDeg);
    m_initialRow->setVisible(row == 0 && (section.mode == HeadingMode::Constant || section.mode == HeadingMode::Linear));
    m_linearRow->setVisible(section.mode == HeadingMode::Linear);
    m_offsetRow->setVisible(section.mode == HeadingMode::Tangent);
    m_targetRow->setVisible(section.mode == HeadingMode::Lock);
    m_remove->setEnabled(sections.size() > 1);

    HeadingProfile profile(sp->spline, sp->headingPlan);
    m_inherited->setVisible(row > 0);
    if (row > 0) m_inherited->setText(profile.valid()
        ? QString("Starts at %1 deg, inherited from the previous section.")
            .arg(profile.evaluate(start).angle * 180.0 / std::numbers::pi, 0, 'f', 2)
        : "The starting heading is inherited from the previous section.");
    QString help;
    switch (section.mode) {
    case HeadingMode::Constant: help = "Holds the initial or inherited field heading."; break;
    case HeadingMode::Tangent: help = "Follows the path tangent plus the optional offset."; break;
    case HeadingMode::Linear: help = "Interpolates heading linearly in u to the end heading, using the shortest turn."; break;
    case HeadingMode::Lock: help = "Faces a fixed field point. The target must be off this part of the path."; break;
    }
    if (row > 0 && (section.mode == HeadingMode::Tangent || section.mode == HeadingMode::Lock))
        help += QString(" Smooth entry: u = %1 to %2; exact following starts after this range.")
        .arg(start, 0, 'f', 4).arg(HeadingProfile::entryBlendEnd(start, section.endU), 0, 'f', 4);
    help += " 0 deg = +X; positive angles turn toward +Y.";
    m_help->setText(help);
    QString status = "Heading is continuous. Playback previews geometry, not robot speed.";
    if (profile.valid() && !profile.requiredStops().empty()) {
        QStringList stops;
        for (double u : profile.requiredStops()) stops << QString::number(u, 'f', 4);
        status += " Future timing must stop at heading-rate changes: u = " + stops.join(", ") + ".";
    }
    m_status->setText(profile.valid() ? status : QString::fromStdString(profile.error()));
    m_status->setStyleSheet(profile.valid() ? "" : "color: #ffb74d;");
    m_updating = false;
}

void HeadingPanel::applyPlan(const HeadingPlan& plan) {
    auto* sp = m_doc.activeSpline();
    if (!sp || sp->locked) return;
    m_undoStack->push(new SetHeadingCommand(m_doc, sp->id, sp->headingPlan, plan, [this] {
        refreshHeading();
        emit headingDataChanged();
    }));
}

void HeadingPanel::commitDetails() {
    if (m_updating) return;
    const auto* sp = m_doc.activeSpline();
    const int row = m_table->currentRow();
    if (!sp || row < 0 || row >= static_cast<int>(sp->headingPlan.sections.size())) return;
    auto plan = sp->headingPlan;
    auto& section = plan.sections[row];
    section.endU = m_endU->value();
    section.mode = static_cast<HeadingMode>(m_mode->currentData().toInt());
    section.endHeadingDeg = m_endHeading->value();
    section.target = {m_targetX->value(), m_targetY->value()};
    section.tangentOffsetDeg = m_offset->value();
    plan.initialHeadingDeg = m_initial->value();
    applyPlan(plan);
}

void HeadingPanel::splitSection() {
    const auto* sp = m_doc.activeSpline();
    if (!sp || sp->locked) return;
    const double u = m_splitU->value();
    auto plan = sp->headingPlan;
    double start = sp->spline.domainMin();
    for (size_t i = 0; i < plan.sections.size(); ++i) {
        if (u >= start + 0.0001 && u <= plan.sections[i].endU - 0.0001) {
            auto first = plan.sections[i];
            first.endU = u;
            const HeadingProfile oldProfile(sp->spline, sp->headingPlan);
            if (first.mode == HeadingMode::Linear && oldProfile.valid())
                first.endHeadingDeg = std::remainder(oldProfile.evaluate(u).angle * 180.0 / std::numbers::pi, 360.0);
            plan.sections.insert(plan.sections.begin() + static_cast<std::ptrdiff_t>(i), first);
            applyPlan(plan);
            m_table->selectRow(static_cast<int>(i+1));
            return;
        }
        start = plan.sections[i].endU;
    }
    m_status->setText("Choose a split u inside a section, at least 0.0001 from its ends.");
}

void HeadingPanel::removeSection() {
    const auto* sp = m_doc.activeSpline();
    const int row = m_table->currentRow();
    if (!sp || sp->locked || sp->headingPlan.sections.size() <= 1 || row < 0) return;
    auto plan = sp->headingPlan;
    if (row > 0) plan.sections[row-1].endU = plan.sections[row].endU;
    plan.sections.erase(plan.sections.begin()+row);
    applyPlan(plan);
}

} // namespace cnubs
