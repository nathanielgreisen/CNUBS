#pragma once

#include <QDialog>
#include <QComboBox>
#include <QSpinBox>
#include <QCheckBox>
#include <QTextEdit>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include "../core/SplineDocument.hpp"
#include "../core/ExportService.hpp"

namespace cnubs {

class ExportDialog : public QDialog {
    Q_OBJECT

public:
    explicit ExportDialog(const SplineDocument& doc, QWidget* parent = nullptr);

private slots:
    void updatePreview();
    void onCopyToClipboard();
    void onSaveToFile();

private:
    const SplineDocument& m_doc;

    QComboBox* m_comboSpline{nullptr};
    QComboBox* m_comboFormat{nullptr};
    QComboBox* m_comboSampling{nullptr};
    QSpinBox* m_spinIntervals{nullptr};
    QSpinBox* m_spinPrecision{nullptr};

    QCheckBox* m_chkDerivs{nullptr};
    QCheckBox* m_chkTangents{nullptr};
    QCheckBox* m_chkHeading{nullptr};
    QCheckBox* m_chkCurvature{nullptr};
    QCheckBox* m_chkArcLength{nullptr};

    QTextEdit* m_txtPreview{nullptr};
    QPushButton* m_btnCopy{nullptr};
    QPushButton* m_btnSave{nullptr};
    QPushButton* m_btnClose{nullptr};
};

} // namespace cnubs
