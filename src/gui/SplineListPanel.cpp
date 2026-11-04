#include "SplineListPanel.hpp"
#include <QInputDialog>
#include <QMessageBox>
#include <QColorDialog>

namespace cnubs {

SplineListPanel::SplineListPanel(SplineDocument& doc, QWidget* parent)
    : QWidget(parent), m_doc(doc) {
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setContentsMargins(6, 6, 6, 6);
    mainLayout->setSpacing(6);

    auto* titleLabel = new QLabel("<b>Spline Trajectories</b>", this);
    mainLayout->addWidget(titleLabel);

    m_listWidget = new QListWidget(this);
    m_listWidget->setSelectionMode(QAbstractItemView::SingleSelection);
    m_listWidget->setMinimumHeight(60);
    mainLayout->addWidget(m_listWidget);

    // Reorder & Action buttons (2 compact rows of 3)
    auto* btnLayout = new QGridLayout();
    btnLayout->setSpacing(4);
    m_btnNew = new QPushButton("New", this);
    m_btnDuplicate = new QPushButton("Duplicate", this);
    m_btnRename = new QPushButton("Rename", this);
    m_btnDelete = new QPushButton("Delete", this);
    m_btnUp = new QPushButton("▲ Up", this);
    m_btnDown = new QPushButton("▼ Down", this);

    btnLayout->addWidget(m_btnNew, 0, 0);
    btnLayout->addWidget(m_btnDuplicate, 0, 1);
    btnLayout->addWidget(m_btnRename, 0, 2);
    btnLayout->addWidget(m_btnDelete, 1, 0);
    btnLayout->addWidget(m_btnUp, 1, 1);
    btnLayout->addWidget(m_btnDown, 1, 2);

    mainLayout->addLayout(btnLayout);

    connect(m_btnNew, &QPushButton::clicked, this, &SplineListPanel::onNewSpline);
    connect(m_btnDuplicate, &QPushButton::clicked, this, &SplineListPanel::onDuplicateSpline);
    connect(m_btnRename, &QPushButton::clicked, this, &SplineListPanel::onRenameSpline);
    connect(m_btnDelete, &QPushButton::clicked, this, &SplineListPanel::onDeleteSpline);
    connect(m_btnUp, &QPushButton::clicked, this, &SplineListPanel::onMoveUp);
    connect(m_btnDown, &QPushButton::clicked, this, &SplineListPanel::onMoveDown);

    connect(m_listWidget, &QListWidget::itemSelectionChanged, this, &SplineListPanel::onItemSelectionChanged);
    connect(m_listWidget, &QListWidget::itemChanged, this, &SplineListPanel::onItemChanged);

    refreshList();
}

void SplineListPanel::refreshList() {
    m_isUpdatingUI = true;
    m_listWidget->clear();

    const auto& splines = m_doc.splines();
    for (size_t i = 0; i < splines.size(); ++i) {
        const auto& sp = splines[i];
        QString text = QString("%1 (%2 pts)")
            .arg(QString::fromStdString(sp.name))
            .arg(sp.path.spline.pointCount());

        auto* item = new QListWidgetItem(text, m_listWidget);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsSelectable | Qt::ItemIsEnabled);
        item->setCheckState(sp.visible ? Qt::Checked : Qt::Unchecked);

        // Visual color indicator
        QPixmap pix(12, 12);
        pix.fill(QColor(QString::fromStdString(sp.curveColor)));
        item->setIcon(QIcon(pix));

        m_listWidget->addItem(item);
    }

    if (m_doc.activeSplineIndex() >= 0 && m_doc.activeSplineIndex() < m_listWidget->count()) {
        m_listWidget->setCurrentRow(m_doc.activeSplineIndex());
    }

    m_btnDelete->setEnabled(m_doc.splines().size() > 1);
    m_isUpdatingUI = false;
}

void SplineListPanel::onNewSpline() {
    m_doc.addSpline();
    refreshList();
    emit splineListModified();
}

void SplineListPanel::onDuplicateSpline() {
    int cur = m_listWidget->currentRow();
    if (cur >= 0) {
        m_doc.duplicateSpline(cur);
        refreshList();
        emit splineListModified();
    }
}

void SplineListPanel::onRenameSpline() {
    int cur = m_listWidget->currentRow();
    if (cur >= 0 && cur < static_cast<int>(m_doc.splines().size())) {
        bool ok = false;
        QString oldName = QString::fromStdString(m_doc.splines()[cur].name);
        QString newName = QInputDialog::getText(this, "Rename Spline", "Enter new spline name:",
                                                QLineEdit::Normal, oldName, &ok);
        if (ok && !newName.trimmed().isEmpty()) {
            m_doc.splines()[cur].name = newName.trimmed().toStdString();
            m_doc.setModified(true);
            refreshList();
            emit splineListModified();
        }
    }
}

void SplineListPanel::onDeleteSpline() {
    int cur = m_listWidget->currentRow();
    if (cur >= 0 && m_doc.splines().size() > 1) {
        m_doc.removeSpline(cur);
        refreshList();
        emit splineListModified();
    }
}

void SplineListPanel::onMoveUp() {
    int cur = m_listWidget->currentRow();
    if (cur > 0) {
        m_doc.moveSplineUp(cur);
        refreshList();
        emit splineListModified();
    }
}

void SplineListPanel::onMoveDown() {
    int cur = m_listWidget->currentRow();
    if (cur >= 0 && cur + 1 < static_cast<int>(m_doc.splines().size())) {
        m_doc.moveSplineDown(cur);
        refreshList();
        emit splineListModified();
    }
}

void SplineListPanel::onItemSelectionChanged() {
    if (m_isUpdatingUI) return;
    int cur = m_listWidget->currentRow();
    if (cur >= 0 && cur != m_doc.activeSplineIndex()) {
        m_doc.setActiveSplineIndex(cur);
        emit activeSplineChanged(cur);
    }
}

void SplineListPanel::onItemChanged(QListWidgetItem* item) {
    if (m_isUpdatingUI || !item) return;
    int row = m_listWidget->row(item);
    if (row >= 0 && row < static_cast<int>(m_doc.splines().size())) {
        bool visible = (item->checkState() == Qt::Checked);
        if (m_doc.splines()[row].visible != visible) {
            m_doc.splines()[row].visible = visible;
            m_doc.setModified(true);
            emit splineListModified();
        }
    }
}

} // namespace cnubs
