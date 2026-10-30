#pragma once

#include <QWidget>
#include <QTableWidget>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QUndoStack>
#include "../core/SplineDocument.hpp"

namespace cnubs {

class HeadingPanel : public QWidget {
    Q_OBJECT
public:
    HeadingPanel(SplineDocument& doc, QUndoStack* undoStack, QWidget* parent = nullptr);
    void refreshHeading();
    void setCurrentParameter(double u);

signals:
    void headingDataChanged();
    void inspectParameter(double u);

private:
    void refreshDetails();
    void commitDetails();
    void splitSection();
    void removeSection();
    void applyPlan(const HeadingPlan& plan);
    SplineDocument& m_doc;
    QUndoStack* m_undoStack;
    bool m_updating{false};
    QTableWidget* m_table;
    QComboBox* m_mode;
    QDoubleSpinBox *m_endU, *m_initial, *m_endHeading, *m_targetX, *m_targetY, *m_splitU, *m_offset;
    QWidget *m_initialRow, *m_linearRow, *m_targetRow, *m_offsetRow;
    QLabel *m_inherited, *m_help, *m_status;
    QPushButton *m_split, *m_remove;
};

} // namespace cnubs
