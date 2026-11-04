#include "InspectorPanel.hpp"
#include "editor/FieldTransform.hpp"
#include <QGridLayout>

namespace cnubs {

InspectorPanel::InspectorPanel(SplineDocument& doc, QWidget* parent)
    : QWidget(parent), m_doc(doc) {
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setContentsMargins(6, 6, 6, 6);
    mainLayout->setSpacing(5);

    auto* titleLabel = new QLabel("<b>Spline Inspector & Kinematics</b>", this);
    mainLayout->addWidget(titleLabel);

    // Parameter u control (Slider + SpinBox)
    auto* uLayout = new QHBoxLayout();
    uLayout->addWidget(new QLabel("Parameter u:", this));

    m_spinU = new QDoubleSpinBox(this);
    m_spinU->setRange(0.0, 1.0);
    m_spinU->setDecimals(4);
    m_spinU->setSingleStep(0.01);
    uLayout->addWidget(m_spinU);

    m_btnPlay = new QPushButton("▶ Play", this);
    m_btnPlay->setCheckable(true);
    m_btnPlay->setToolTip("Play/Pause traversing parameter u from 0 to 1 at a constant pace");
    m_btnPlay->setMaximumWidth(75);
    uLayout->addWidget(m_btnPlay);

    mainLayout->addLayout(uLayout);

    m_sliderU = new QSlider(Qt::Horizontal, this);
    m_sliderU->setRange(0, 1000);
    m_sliderU->setValue(0);
    mainLayout->addWidget(m_sliderU);

    m_playTimer = new QTimer(this);
    m_playTimer->setInterval(30);
    connect(m_playTimer, &QTimer::timeout, this, &InspectorPanel::onPlaybackTick);
    connect(m_btnPlay, &QPushButton::toggled, this, &InspectorPanel::onPlayToggled);

    // Grid of kinematic and geometric attributes
    auto* grid = new QGridLayout();
    grid->setSpacing(4);

    m_lblPosition       = new QLabel("(0.00, 0.00) in", this);
    m_lblVelocity       = new QLabel("(0.00, 0.00)", this);
    m_lblAcceleration   = new QLabel("(0.00, 0.00)", this);
    m_lblJerk           = new QLabel("(0.00, 0.00)", this);
    m_lblTangent        = new QLabel("(0.00, 0.00)", this);
    m_lblHeading        = new QLabel("0.00°", this);
    m_lblCurvature      = new QLabel("0.0000 1/in", this);
    m_lblArcLength      = new QLabel("0.00 in", this);
    m_lblRemainingLength= new QLabel("0.00 in", this);
    m_lblBoundsStatus   = new QLabel("INSIDE FIELD", this);
    m_lblBoundsStatus->setStyleSheet("QLabel { color: #4caf50; font-weight: bold; }");

    // Dual-column grid of kinematic and geometric attributes (5 rows instead of 10)
    grid->addWidget(new QLabel("<b>Position C(u):</b>", this), 0, 0);
    grid->addWidget(m_lblPosition, 0, 1);
    grid->addWidget(new QLabel("<b>Heading θ:</b>", this), 0, 2);
    grid->addWidget(m_lblHeading, 0, 3);

    grid->addWidget(new QLabel("<b>1st Deriv C':</b>", this), 1, 0);
    grid->addWidget(m_lblVelocity, 1, 1);
    grid->addWidget(new QLabel("<b>Curvature κ:</b>", this), 1, 2);
    grid->addWidget(m_lblCurvature, 1, 3);

    grid->addWidget(new QLabel("<b>2nd Deriv C'':</b>", this), 2, 0);
    grid->addWidget(m_lblAcceleration, 2, 1);
    grid->addWidget(new QLabel("<b>Arc Length:</b>", this), 2, 2);
    grid->addWidget(m_lblArcLength, 2, 3);

    grid->addWidget(new QLabel("<b>3rd Deriv C''':</b>", this), 3, 0);
    grid->addWidget(m_lblJerk, 3, 1);
    grid->addWidget(new QLabel("<b>Remaining:</b>", this), 3, 2);
    grid->addWidget(m_lblRemainingLength, 3, 3);

    grid->addWidget(new QLabel("<b>Unit Tangent:</b>", this), 4, 0);
    grid->addWidget(m_lblTangent, 4, 1);
    grid->addWidget(new QLabel("<b>Field Bounds:</b>", this), 4, 2);
    grid->addWidget(m_lblBoundsStatus, 4, 3);

    mainLayout->addLayout(grid);

    connect(m_sliderU, &QSlider::valueChanged, this, &InspectorPanel::onSliderValueChanged);
    connect(m_spinU, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &InspectorPanel::onSpinValueChanged);

    refreshInspector();
}

void InspectorPanel::refreshInspector() {
    const auto* sp = m_doc.activeSpline();
    m_headingProfile = sp ? HeadingProfile(sp->path.spline, sp->path.headingPlan) : HeadingProfile{};
    if (!sp || !sp->path.spline.isValid() || !sp->visible) {
        stopPlayback();
        m_spinU->setEnabled(false);
        m_sliderU->setEnabled(false);
        if (m_btnPlay) m_btnPlay->setEnabled(false);
        return;
    }

    double uMin = sp->path.spline.domainMin();
    double uMax = sp->path.spline.domainMax();

    m_isUpdatingUI = true;
    m_spinU->setEnabled(true);
    m_sliderU->setEnabled(true);
    if (m_btnPlay) m_btnPlay->setEnabled(!sp->locked && m_headingProfile.valid());
    m_spinU->setRange(uMin, uMax);

    if (m_currentU < uMin || m_currentU > uMax) {
        m_currentU = uMin;
    }
    m_spinU->setValue(m_currentU);

    double fraction = (uMax > uMin) ? ((m_currentU - uMin) / (uMax - uMin)) : 0.0;
    m_sliderU->setValue(static_cast<int>(fraction * 1000.0));
    m_isUpdatingUI = false;

    updateInspectionValues();
}

bool InspectorPanel::isPlaying() const {
    return m_playTimer && m_playTimer->isActive();
}

void InspectorPanel::stopPlayback() {
    if (m_playTimer && m_playTimer->isActive()) {
        m_playTimer->stop();
    }
    if (m_btnPlay && m_btnPlay->isChecked()) {
        m_btnPlay->blockSignals(true);
        m_btnPlay->setChecked(false);
        m_btnPlay->setText("▶ Play");
        m_btnPlay->blockSignals(false);
    }
}

void InspectorPanel::onPlayToggled(bool checked) {
    if (checked) {
        const auto* sp = m_doc.activeSpline();
        if (!sp || !sp->path.spline.isValid() || !sp->visible || !m_headingProfile.valid()) {
            stopPlayback();
            return;
        }

        double uMin = sp->path.spline.domainMin();
        double uMax = sp->path.spline.domainMax();
        // If already at or very near the end, restart from beginning
        if (m_currentU >= uMax - 1e-4) {
            setParameter(uMin);
        }

        m_btnPlay->setText("⏸ Pause");
        m_playbackElapsed.restart();
        m_playTimer->start();
    } else {
        m_playTimer->stop();
        m_btnPlay->setText("▶ Play");
    }
}

void InspectorPanel::onPlaybackTick() {
    const auto* sp = m_doc.activeSpline();
    if (!sp || !sp->path.spline.isValid() || !sp->visible) {
        stopPlayback();
        return;
    }

    double uMin = sp->path.spline.domainMin();
    double uMax = sp->path.spline.domainMax();
    if (uMax <= uMin) {
        stopPlayback();
        return;
    }

    qint64 elapsedMs = m_playbackElapsed.restart();
    double dt = static_cast<double>(elapsedMs) / 1000.0;
    if (dt > 0.1) dt = 0.03; // Clamp for stability

    double du = ((uMax - uMin) / m_playbackDuration) * dt;
    double newU = m_currentU + du;

    if (newU >= uMax) {
        setParameter(uMax);
        stopPlayback();
    } else {
        setParameter(newU);
    }
}

void InspectorPanel::setParameter(double u) {
    const auto* sp = m_doc.activeSpline();
    if (!sp) return;

    double uMin = sp->path.spline.domainMin();
    double uMax = sp->path.spline.domainMax();
    m_currentU = std::clamp(u, uMin, uMax);

    m_isUpdatingUI = true;
    m_spinU->setValue(m_currentU);
    double fraction = (uMax > uMin) ? ((m_currentU - uMin) / (uMax - uMin)) : 0.0;
    m_sliderU->setValue(static_cast<int>(fraction * 1000.0));
    m_isUpdatingUI = false;

    updateInspectionValues();
    emit inspectorParameterChanged(m_currentU);
}

void InspectorPanel::onSliderValueChanged(int value) {
    if (m_isUpdatingUI) return;
    if (m_playTimer && m_playTimer->isActive()) {
        m_playbackElapsed.restart();
    }
    const auto* sp = m_doc.activeSpline();
    if (!sp) return;

    double uMin = sp->path.spline.domainMin();
    double uMax = sp->path.spline.domainMax();
    double u = uMin + (static_cast<double>(value) / 1000.0) * (uMax - uMin);

    setParameter(u);
}

void InspectorPanel::onSpinValueChanged(double value) {
    if (m_isUpdatingUI) return;
    if (m_playTimer && m_playTimer->isActive()) {
        m_playbackElapsed.restart();
    }
    setParameter(value);
}

void InspectorPanel::updateInspectionValues() {
    const auto* sp = m_doc.activeSpline();
    if (!sp || !sp->path.spline.isValid()) {
        m_lblPosition->setText("-");
        m_lblVelocity->setText("-");
        m_lblAcceleration->setText("-");
        m_lblJerk->setText("-");
        m_lblTangent->setText("-");
        m_lblHeading->setText("-");
        m_lblCurvature->setText("-");
        m_lblArcLength->setText("-");
        m_lblRemainingLength->setText("-");
        m_lblBoundsStatus->setText("-");
        return;
    }

    const auto& spline = sp->path.spline;
    Vec2 pos = spline.evaluate(m_currentU);
    Vec2 vel = spline.derivative(m_currentU, 1);
    Vec2 acc = spline.derivative(m_currentU, 2);
    Vec2 jrk = spline.derivative(m_currentU, 3);
    Vec2 tan = spline.unitTangent(m_currentU);
    double heading = m_headingProfile.valid()
        ? m_headingProfile.evaluate(m_currentU).angle * 180.0 / std::acos(-1.0) : 0.0;
    double curv = spline.curvature(m_currentU);

    double totalLen = spline.totalArcLength(200);
    double s = spline.approximateArcLength(spline.domainMin(), m_currentU, 100);
    double rem = std::max(0.0, totalLen - s);

    m_lblPosition->setText(QString("(%1, %2) in").arg(pos.x, 0, 'f', 2).arg(pos.y, 0, 'f', 2));
    m_lblVelocity->setText(QString("(%1, %2) in/u").arg(vel.x, 0, 'f', 2).arg(vel.y, 0, 'f', 2));
    m_lblAcceleration->setText(QString("(%1, %2) in/u²").arg(acc.x, 0, 'f', 2).arg(acc.y, 0, 'f', 2));
    m_lblJerk->setText(QString("(%1, %2) in/u³").arg(jrk.x, 0, 'f', 2).arg(jrk.y, 0, 'f', 2));
    m_lblTangent->setText(QString("(%1, %2)").arg(tan.x, 0, 'f', 3).arg(tan.y, 0, 'f', 3));
    m_lblHeading->setText(m_headingProfile.valid() ? QString("%1°").arg(heading, 0, 'f', 1) : "Undefined");
    m_lblHeading->setToolTip(QString::fromStdString(m_headingProfile.error()));
    m_lblCurvature->setText(QString("%1 1/in").arg(curv, 0, 'f', 5));
    m_lblArcLength->setText(QString("%1 in").arg(s, 0, 'f', 2));
    m_lblRemainingLength->setText(QString("%1 in").arg(rem, 0, 'f', 2));

    bool inBounds = FieldTransform::isWithinField(pos);
    if (inBounds) {
        m_lblBoundsStatus->setText("INSIDE FIELD");
        m_lblBoundsStatus->setStyleSheet("QLabel { color: #4caf50; font-weight: bold; }");
    } else {
        m_lblBoundsStatus->setText("OUT OF BOUNDS");
        m_lblBoundsStatus->setStyleSheet("QLabel { color: #f44336; font-weight: bold; }");
    }
}

} // namespace cnubs
