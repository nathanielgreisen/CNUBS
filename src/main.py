import sys
from pathlib import Path

if not getattr(sys, "frozen", False):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "build" / "pybind"))

from PySide6.QtWidgets import QApplication, QWidget
from PySide6.QtGui import QIcon
from layoutManger import initLayout
from resourcePaths import resource_path

# Creates and runs the application
def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS Path Editor")
    icon = QIcon(resource_path("CNUBS.svg"))
    window.setWindowIcon(icon)
    app.setWindowIcon(icon)
    window.resize(1280, 720) # default size, this might change
    
    initLayout(window) # create the page

    window.show()
    sys.exit(app.exec())

# allows running directly from this file
if __name__ == "__main__":
    main()
