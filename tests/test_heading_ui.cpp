#include "gui/HeadingPanel.hpp"
#include "gui/UndoCommands.hpp"
#include "gui/InspectorPanel.hpp"
#include "gui/ExportDialog.hpp"
#include <QApplication>
#include <QCheckBox>
#include <QTextEdit>
#include <iostream>
#include <stdexcept>
#include <numbers>

using namespace cnubs;
namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
template<class T> T* control(QWidget& parent, const char* name) {
    auto* result = parent.findChild<T*>(name);
    require(result != nullptr, name);
    return result;
}
}
int main(int argc, char** argv) {
    QApplication app(argc, argv);
    try {
        {
            SplineDocument exportDoc;
            ExportDialog options(exportDoc);
            auto* preview = options.findChild<QTextEdit*>();
            auto boxes = options.findChildren<QCheckBox*>();
            bool tested = false;
            for (auto* box : boxes) {
                if (!box->text().contains("heading", Qt::CaseInsensitive)) continue;
                box->setChecked(false);
                require(!preview->toPlainText().contains("heading_degrees"), "Unchecking heading updates the export preview");
                box->setChecked(true);
                require(preview->toPlainText().contains("heading_degrees"), "Checking heading restores the export field");
                tested = true;
            }
            require(tested, "Heading export checkbox exists");
        }
        {
            SplineDocument pointDoc;
            QUndoStack pointUndo;
            const auto original = pointDoc.activeSpline()->path.spline.controlPoints()[1];
            pointUndo.push(new SetPointCoordinateCommand(pointDoc, 0, 1, original, {12,34}, [] {}));
            require(pointDoc.activeSpline()->path.spline.controlPoints()[1] == Vec2(12,34), "Coordinate entry changes the point");
            require(pointUndo.undoText() == "Edit Point 1 Coordinates", "Coordinate entry retains its undo label");
            pointUndo.undo();
            require(pointDoc.activeSpline()->path.spline.controlPoints()[1] == original, "Coordinate undo restores the point");
            pointUndo.redo();
            require(pointDoc.activeSpline()->path.spline.controlPoints()[1] == Vec2(12,34), "Coordinate redo restores the edit");
            pointUndo.push(new MoveControlPointCommand(pointDoc, 0, 1, {12,34}, {56,78}, [] {}));
            require(pointUndo.undoText() == "Move Control Point 1", "Dragging retains its undo label");
            pointUndo.undo();
            require(pointDoc.activeSpline()->path.spline.controlPoints()[1] == Vec2(12,34), "Drag undo uses the same reversible operation");
        }
        SplineDocument doc;
        QUndoStack undo;
        HeadingPanel panel(doc, &undo);
        InspectorPanel inspector(doc);
        QObject::connect(&panel, &HeadingPanel::headingDataChanged, &inspector, &InspectorPanel::refreshInspector);
        panel.resize(430, 600);
        panel.show();
        app.processEvents();
        auto* table = control<QTableWidget>(panel, "headingSections");
        auto* mode = control<QComboBox>(panel, "headingMode");
        require(mode->count() == 4 && mode->itemText(0) == "Constant heading"
            && mode->itemText(1) == "Tangent heading" && mode->itemText(2) == "Linear heading"
            && mode->itemText(3) == "Lock heading", "The four headings use the requested names and order");
        control<QDoubleSpinBox>(panel, "tangentOffset")->setValue(30);
        // Motion angles are float radians, so allow float rounding in degrees.
        require(std::abs(HeadingProfile(doc.activeSpline()->path.spline, doc.activeSpline()->path.headingPlan)
            .evaluate(0).angle * 180/std::numbers::pi - 75) < 1e-5, "Tangent offset updates heading");
        control<QDoubleSpinBox>(panel, "tangentOffset")->setValue(0);
        mode->setCurrentIndex(mode->findData(static_cast<int>(HeadingMode::Constant)));
        control<QDoubleSpinBox>(panel, "initialHeading")->setValue(75);
        require(doc.activeSpline()->path.headingPlan.initialHeadingDeg == 75, "Initial heading edits document");
        bool displayed = false;
        for (auto* label : inspector.findChildren<QLabel*>()) displayed |= label->text() == "75.0°";
        require(displayed, "Inspector displays robot heading, not tangent");
        control<QDoubleSpinBox>(panel, "headingSplitU")->setValue(.4);
        control<QPushButton>(panel, "splitHeadingSection")->click();
        require(table->rowCount() == 2 && table->currentRow() == 1, "Split selects new section");
        mode->setCurrentIndex(mode->findData(static_cast<int>(HeadingMode::Linear)));
        control<QDoubleSpinBox>(panel, "linearEndHeading")->setValue(135);
        const auto& sp = *doc.activeSpline();
        require(std::abs(HeadingProfile(sp.path.spline, sp.path.headingPlan).evaluate(1).angle * 180/std::numbers::pi - 135) < 1e-5, "Linear UI reaches heading");
        table->selectRow(0);
        control<QDoubleSpinBox>(panel, "headingEndU")->setValue(.35);
        require(doc.activeSpline()->path.headingPlan.sections.front().endU == .35, "Shared boundary edits");
        require(table->item(1,0)->text() == "0.3500", "Next range follows shared boundary");
        undo.undo();
        require(table->item(1,0)->text() == "0.4000", "Undo refreshes heading UI");
        undo.redo();
        require(table->item(1,0)->text() == "0.3500", "Redo refreshes heading UI");
        table->selectRow(1);
        mode->setCurrentIndex(mode->findData(static_cast<int>(HeadingMode::Lock)));
        control<QDoubleSpinBox>(panel, "headingTargetX")->setValue(68);
        control<QDoubleSpinBox>(panel, "headingTargetY")->setValue(62);
        require(HeadingProfile(sp.path.spline, sp.path.headingPlan).valid(), "Target edits update profile");
        control<QPushButton>(panel, "removeHeadingSection")->click();
        require(table->rowCount() == 1 && sp.path.headingPlan.sections.front().endU == 1, "Remove keeps full coverage");
        undo.undo();
        require(table->rowCount() == 2, "Undo restores removed section");
        doc.activeSpline()->locked = true;
        panel.refreshHeading();
        require(!mode->isEnabled(), "Locked spline cannot edit headings");
        doc.activeSpline()->locked = false;
        panel.refreshHeading();

        // Invalid targets stop heading playback/export instead of substituting a tangent.
        doc.activeSpline()->path.spline = QuarticCNUBS({{0,0},{25,0},{50,0},{75,0},{100,0}}, KnotGenerator::generateOpenUniform(5));
        doc.activeSpline()->path.headingPlan.sections = {{1, HeadingMode::Lock, 0, {50,0}}};
        panel.refreshHeading();
        inspector.refreshInspector();
        require(!control<QLabel>(panel, "headingStatus")->text().contains("Heading is continuous"), "Invalid heading explains problem");
        for (auto* button : inspector.findChildren<QPushButton*>())
            require(!button->isEnabled(), "Invalid heading disables playback");
        ExportDialog exporter(doc);
        require(exporter.findChild<QTextEdit*>()->toPlainText().startsWith("Heading needs attention:"), "Export explains invalid heading");
        for (auto* button : exporter.findChildren<QPushButton*>())
            if (button->text() != "Close") require(!button->isEnabled(), "Invalid heading cannot save/copy export");
        std::cout << "Heading UI editing, split/remove, undo/redo, inspector and invalid export passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
}
