#pragma once

#include <QWidget>
#include <QTableWidget>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QUndoStack>
#include "../core/SplineDocument.hpp"

namespace cnubs {

class KnotPanel : public QWidget {
    Q_OBJECT

public:
    explicit KnotPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent = nullptr);

    void refreshKnots();

signals:
    void knotDataChanged();

private slots:
    void onKnotModeChanged(int index);
    void onKnotTableCellChanged(int row, int column);
    void onRecalculateChordLength();
    void onGenerateOpenUniform();
    void onNormalizeDomain();

private:
    SplineDocument& m_doc;
    QUndoStack* m_undoStack{nullptr};

    QComboBox* m_comboMode{nullptr};
    QLabel* m_lblDomain{nullptr};
    QLabel* m_lblContinuity{nullptr};
    QLabel* m_lblMultiplicity{nullptr};
    QLabel* m_lblValidationStatus{nullptr};
    QTableWidget* m_tableInterior{nullptr};
    QPushButton* m_btnRecalcChord{nullptr};
    QPushButton* m_btnOpenUniform{nullptr};
    QPushButton* m_btnNormalize{nullptr};

    bool m_isUpdatingUI{false};
};

} // namespace cnubs
