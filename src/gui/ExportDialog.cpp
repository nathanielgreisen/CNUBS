#include "ExportDialog.hpp"
#include <QFileDialog>
#include <QClipboard>
#include <QApplication>
#include <QMessageBox>
#include <QGroupBox>
#include <fstream>
#include <filesystem>

namespace cnubs {

ExportDialog::ExportDialog(const SplineDocument& doc, QWidget* parent)
    : QDialog(parent), m_doc(doc) {
    setWindowTitle("Export CNUBS Trajectory");
    resize(720, 600);

    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(8);

    // Options Group
    auto* optionsGroup = new QGroupBox("Export Configuration", this);
    auto* optGrid = new QGridLayout(optionsGroup);

    // Spline Target
    optGrid->addWidget(new QLabel("Spline Target:", this), 0, 0);
    m_comboSpline = new QComboBox(this);
    m_comboSpline->addItem("Active Spline", -1);
    for (size_t i = 0; i < m_doc.splines().size(); ++i) {
        m_comboSpline->addItem(QString::fromStdString(m_doc.splines()[i].name), static_cast<int>(i));
    }
    optGrid->addWidget(m_comboSpline, 0, 1);

    // Format
    optGrid->addWidget(new QLabel("Format:", this), 0, 2);
    m_comboFormat = new QComboBox(this);
    m_comboFormat->addItem("CSV (Comma-Separated)", static_cast<int>(ExportFormat::CSV));
    m_comboFormat->addItem("JSON (Trajectory Data)", static_cast<int>(ExportFormat::JSON));
    m_comboFormat->addItem("C++ Header (std::array)", static_cast<int>(ExportFormat::CppHeader));
    optGrid->addWidget(m_comboFormat, 0, 3);

    // Sampling Mode
    optGrid->addWidget(new QLabel("Sampling Mode:", this), 1, 0);
    m_comboSampling = new QComboBox(this);
    m_comboSampling->addItem("Arc-Length Uniform (Recommended for Robots)", static_cast<int>(SamplingMode::ArcLength));
    m_comboSampling->addItem("Parameter Uniform", static_cast<int>(SamplingMode::Parameter));
    optGrid->addWidget(m_comboSampling, 1, 1);

    // Intervals & Precision
    optGrid->addWidget(new QLabel("Intervals (S):", this), 1, 2);
    m_spinIntervals = new QSpinBox(this);
    m_spinIntervals->setRange(1, 10000);
    m_spinIntervals->setValue(50); // 50 intervals -> 51 samples
    m_spinIntervals->setSuffix(" intervals (S+1 pts)");
    optGrid->addWidget(m_spinIntervals, 1, 3);

    optGrid->addWidget(new QLabel("Decimal Precision:", this), 2, 0);
    m_spinPrecision = new QSpinBox(this);
    m_spinPrecision->setRange(1, 10);
    m_spinPrecision->setValue(4);
    optGrid->addWidget(m_spinPrecision, 2, 1);

    mainLayout->addWidget(optionsGroup);

    // Columns / Fields group
    auto* colsGroup = new QGroupBox("Include Optional Fields", this);
    auto* colLayout = new QHBoxLayout(colsGroup);
    m_chkArcLength  = new QCheckBox("Cumulative Arc Length", this);
    m_chkDerivs     = new QCheckBox("Derivatives (C', C'', C''')", this);
    m_chkTangents   = new QCheckBox("Unit Tangents", this);
    m_chkHeading    = new QCheckBox("Heading (°)", this);
    m_chkCurvature  = new QCheckBox("Curvature (1/in)", this);

    m_chkArcLength->setChecked(true);
    m_chkDerivs->setChecked(true);
    m_chkTangents->setChecked(true);
    m_chkHeading->setChecked(true);
    m_chkCurvature->setChecked(true);

    colLayout->addWidget(m_chkArcLength);
    colLayout->addWidget(m_chkDerivs);
    colLayout->addWidget(m_chkTangents);
    colLayout->addWidget(m_chkHeading);
    colLayout->addWidget(m_chkCurvature);
    mainLayout->addWidget(colsGroup);

    // Preview
    mainLayout->addWidget(new QLabel("<b>Live Export Preview:</b>", this));
    m_txtPreview = new QTextEdit(this);
    m_txtPreview->setReadOnly(true);
    QFont monoFont("Courier New");
    monoFont.setStyleHint(QFont::Monospace);
    monoFont.setPointSize(9);
    m_txtPreview->setFont(monoFont);
    mainLayout->addWidget(m_txtPreview);

    // Bottom action buttons
    auto* btnLayout = new QHBoxLayout();
    m_btnCopy = new QPushButton("Copy to Clipboard", this);
    m_btnSave = new QPushButton("Save to File...", this);
    m_btnSave->setDefault(true);
    m_btnClose = new QPushButton("Close", this);

    btnLayout->addWidget(m_btnCopy);
    btnLayout->addWidget(m_btnSave);
    btnLayout->addStretch();
    btnLayout->addWidget(m_btnClose);
    mainLayout->addLayout(btnLayout);

    connect(m_comboSpline, qOverload<int>(&QComboBox::currentIndexChanged), this, &ExportDialog::updatePreview);
    connect(m_comboFormat, qOverload<int>(&QComboBox::currentIndexChanged), this, &ExportDialog::updatePreview);
    connect(m_comboSampling, qOverload<int>(&QComboBox::currentIndexChanged), this, &ExportDialog::updatePreview);
    connect(m_spinIntervals, qOverload<int>(&QSpinBox::valueChanged), this, &ExportDialog::updatePreview);
    connect(m_spinPrecision, qOverload<int>(&QSpinBox::valueChanged), this, &ExportDialog::updatePreview);
    connect(m_chkArcLength, &QCheckBox::stateChanged, this, &ExportDialog::updatePreview);
    connect(m_chkDerivs, &QCheckBox::stateChanged, this, &ExportDialog::updatePreview);
    connect(m_chkTangents, &QCheckBox::stateChanged, this, &ExportDialog::updatePreview);
    connect(m_chkHeading, &QCheckBox::stateChanged, this, &ExportDialog::updatePreview);
    connect(m_chkCurvature, &QCheckBox::stateChanged, this, &ExportDialog::updatePreview);

    connect(m_btnCopy, &QPushButton::clicked, this, &ExportDialog::onCopyToClipboard);
    connect(m_btnSave, &QPushButton::clicked, this, &ExportDialog::onSaveToFile);
    connect(m_btnClose, &QPushButton::clicked, this, &ExportDialog::reject);

    updatePreview();
}

void ExportDialog::updatePreview() {
    const SplineData* sp = nullptr;
    int dataIdx = m_comboSpline->currentData().toInt();
    if (dataIdx >= 0 && dataIdx < static_cast<int>(m_doc.splines().size())) {
        sp = &m_doc.splines()[dataIdx];
    } else {
        sp = m_doc.activeSpline();
    }

    if (!sp || !sp->spline.isValid()) {
        m_txtPreview->setText("// Error: No valid active spline to export.");
        m_btnCopy->setEnabled(false);
        m_btnSave->setEnabled(false);
        return;
    }

    ExportOptions opt;
    opt.format = static_cast<ExportFormat>(m_comboFormat->currentData().toInt());
    opt.samplingMode = static_cast<SamplingMode>(m_comboSampling->currentData().toInt());
    opt.intervals = m_spinIntervals->value();
    opt.precision = m_spinPrecision->value();
    opt.includeArcLength = m_chkArcLength->isChecked();
    opt.includeDerivatives = m_chkDerivs->isChecked();
    opt.includeTangents = m_chkTangents->isChecked();
    opt.includeHeading = m_chkHeading->isChecked();
    opt.includeCurvature = m_chkCurvature->isChecked();

    try {
        std::string text = ExportService::exportSpline(sp->name, sp->spline, opt, &sp->headingPlan);
        m_txtPreview->setText(QString::fromStdString(text));
        m_btnCopy->setEnabled(true);
        m_btnSave->setEnabled(true);
    } catch (const std::exception& error) {
        m_txtPreview->setPlainText("Heading needs attention: " + QString::fromUtf8(error.what()));
        m_btnCopy->setEnabled(false);
        m_btnSave->setEnabled(false);
    }
}

void ExportDialog::onCopyToClipboard() {
    QClipboard* clipboard = QApplication::clipboard();
    clipboard->setText(m_txtPreview->toPlainText());
    QMessageBox::information(this, "Copied", "Trajectory samples successfully copied to clipboard.");
}

void ExportDialog::onSaveToFile() {
    auto fmt = static_cast<ExportFormat>(m_comboFormat->currentData().toInt());
    QString filter;
    QString defExt;
    if (fmt == ExportFormat::CSV) {
        filter = "CSV Files (*.csv);;All Files (*)";
        defExt = "csv";
    } else if (fmt == ExportFormat::JSON) {
        filter = "JSON Files (*.json);;All Files (*)";
        defExt = "json";
    } else {
        filter = "C++ Header Files (*.hpp *.h);;All Files (*)";
        defExt = "hpp";
    }

    QString path = QFileDialog::getSaveFileName(this, "Export Trajectory", QString("trajectory.%1").arg(defExt), filter);
    if (!path.isEmpty()) {
            std::ofstream ofs(std::filesystem::path(path.toStdU16String()));
        if (ofs.is_open()) {
            ofs << m_txtPreview->toPlainText().toStdString();
            QMessageBox::information(this, "Export Successful", QString("Successfully exported to:\n%1").arg(path));
        } else {
            QMessageBox::critical(this, "Export Error", "Failed to open file for writing.");
        }
    }
}

} // namespace cnubs
