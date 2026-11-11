import sys
from pathlib import Path

# Find the CMake-built extension when running this file directly
# We should remove this later when the application is actually packaged
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "build" / "pybind"))

from PySide6.QtWidgets import QApplication, QWidget
from PySide6.QtGui import QIcon
from layoutManger import initLayout

# Creates and runs the application
def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS Path Editor")
    icon = QIcon("resources/CNUBS.svg")
    window.setWindowIcon(icon)
    app.setWindowIcon(icon)
    window.resize(1280, 720) # default size, this might change
    
    initLayout(window) # create the page

    window.show()
    sys.exit(app.exec())

# allows running directly from this file
if __name__ == "__main__":
    main()
