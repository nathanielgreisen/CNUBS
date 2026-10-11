#pragma once

#include <QWidget>
#include <QTableWidget>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QComboBox>
#include <QCheckBox>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QUndoStack>
#include "../core/SplineDocument.hpp"

namespace cnubs {

class ControlPointPanel : public QWidget {
    Q_OBJECT

public:
    explicit ControlPointPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent = nullptr);

    void refreshPoints();
    void selectPoint(int index);

signals:
    void pointSelectionChanged(int index);
    void splineDataChanged();
    void snapIntervalChanged(double snapInches);
    void constrainToFieldChanged(bool constrain);

private slots:
    void onTableRowSelected();
    void onTableCellChanged(int row, int column);
    void onSpinXChanged(double val);
    void onSpinYChanged(double val);
    void onAddShapePoint();
    void onInsertKnot();
    void onDeletePoint();
    void onSnapChanged(int index);
    void onConstrainChanged(Qt::CheckState state);

private:
    SplineDocument& m_doc;
    QUndoStack* m_undoStack{nullptr};

    QTableWidget* m_table{nullptr};
    QDoubleSpinBox* m_spinX{nullptr};
    QDoubleSpinBox* m_spinY{nullptr};
    QPushButton* m_btnAddPoint{nullptr};
    QPushButton* m_btnInsertKnot{nullptr};
    QPushButton* m_btnDeletePoint{nullptr};
    QComboBox* m_comboSnap{nullptr};
    QCheckBox* m_chkConstrain{nullptr};

    int m_selectedPointIndex{-1};
    bool m_isUpdatingUI{false};
};

} // namespace cnubs
