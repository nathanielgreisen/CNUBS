#pragma once

#include <QWidget>
#include <QListWidget>
#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include "../core/SplineDocument.hpp"

namespace cnubs {

class SplineListPanel : public QWidget {
    Q_OBJECT

public:
    explicit SplineListPanel(SplineDocument& doc, QWidget* parent = nullptr);

    void refreshList();

signals:
    void activeSplineChanged(int index);
    void splineListModified();

private slots:
    void onNewSpline();
    void onDuplicateSpline();
    void onRenameSpline();
    void onDeleteSpline();
    void onMoveUp();
    void onMoveDown();
    void onItemSelectionChanged();
    void onItemChanged(QListWidgetItem* item);

private:
    SplineDocument& m_doc;
    QListWidget* m_listWidget{nullptr};
    QPushButton* m_btnNew{nullptr};
    QPushButton* m_btnDuplicate{nullptr};
    QPushButton* m_btnRename{nullptr};
    QPushButton* m_btnDelete{nullptr};
    QPushButton* m_btnUp{nullptr};
    QPushButton* m_btnDown{nullptr};
    bool m_isUpdatingUI{false};
};

} // namespace cnubs
