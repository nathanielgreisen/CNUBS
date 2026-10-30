#pragma once

#include <QWidget>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTimer>
#include <QElapsedTimer>
#include <QLabel>
#include <QCheckBox>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include "../core/SplineDocument.hpp"

namespace cnubs {

class InspectorPanel : public QWidget {
    Q_OBJECT

public:
    explicit InspectorPanel(SplineDocument& doc, QWidget* parent = nullptr);

    void setParameter(double u);
    [[nodiscard]] double currentParameter() const noexcept { return m_currentU; }

    void refreshInspector();
    void stopPlayback();
    [[nodiscard]] bool isPlaying() const;

signals:
    void inspectorParameterChanged(double u);

private slots:
    void onSliderValueChanged(int value);
    void onSpinValueChanged(double value);
    void onPlayToggled(bool checked);
    void onPlaybackTick();

private:
    void updateInspectionValues();

    SplineDocument& m_doc;
    double m_currentU{0.0};
    bool m_isUpdatingUI{false};
    HeadingProfile m_headingProfile;

    QSlider* m_sliderU{nullptr};
    QDoubleSpinBox* m_spinU{nullptr};
    QPushButton* m_btnPlay{nullptr};

    QTimer* m_playTimer{nullptr};
    QElapsedTimer m_playbackElapsed;
    double m_playbackDuration{3.5}; // Duration in seconds to traverse from u=0 to 1

    QLabel* m_lblPosition{nullptr};
    QLabel* m_lblVelocity{nullptr};
    QLabel* m_lblAcceleration{nullptr};
    QLabel* m_lblJerk{nullptr};
    QLabel* m_lblTangent{nullptr};
    QLabel* m_lblHeading{nullptr};
    QLabel* m_lblCurvature{nullptr};
    QLabel* m_lblArcLength{nullptr};
    QLabel* m_lblRemainingLength{nullptr};
    QLabel* m_lblBoundsStatus{nullptr};
};

} // namespace cnubs
