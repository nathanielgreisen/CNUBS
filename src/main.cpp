#include <QApplication>
#include <QStyleFactory>
#include <QPalette>
#include <QColor>
#include "gui/MainWindow.hpp"

#ifdef Q_OS_MACOS
namespace cnubs { void installMacAccessibilityWorkaround(); }
#endif

static void applyDarkEngineeringTheme(QApplication& app) {
    app.setStyle(QStyleFactory::create("Fusion"));

    QPalette darkPalette;
    darkPalette.setColor(QPalette::Window, QColor(33, 33, 33));
    darkPalette.setColor(QPalette::WindowText, QColor(240, 240, 240));
    darkPalette.setColor(QPalette::Base, QColor(24, 24, 24));
    darkPalette.setColor(QPalette::AlternateBase, QColor(38, 38, 38));
    darkPalette.setColor(QPalette::ToolTipBase, QColor(255, 255, 255));
    darkPalette.setColor(QPalette::ToolTipText, QColor(255, 255, 255));
    darkPalette.setColor(QPalette::Text, QColor(240, 240, 240));
    darkPalette.setColor(QPalette::Button, QColor(48, 48, 48));
    darkPalette.setColor(QPalette::ButtonText, QColor(240, 240, 240));
    darkPalette.setColor(QPalette::BrightText, Qt::red);
    darkPalette.setColor(QPalette::Link, QColor(33, 150, 243));
    darkPalette.setColor(QPalette::Highlight, QColor(33, 150, 243));
    darkPalette.setColor(QPalette::HighlightedText, Qt::white);
    darkPalette.setColor(QPalette::Disabled, QPalette::Text, QColor(128, 128, 128));
    darkPalette.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(128, 128, 128));

    app.setPalette(darkPalette);
}

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
#ifdef Q_OS_MACOS
    cnubs::installMacAccessibilityWorkaround();
#endif

    QApplication::setApplicationName("CNUBS Path Editor");
    QApplication::setOrganizationName("Robotics Engineering");
    QApplication::setApplicationVersion("1.0.0");

    applyDarkEngineeringTheme(app);

    cnubs::MainWindow window;
    window.show();

    return app.exec();
}
