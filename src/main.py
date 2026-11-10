import sys
from pathlib import Path

# Find the CMake-built extension when running this file directly, DEBUG ONLY, remove later
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "build" / "pybind"))

from PySide6.QtWidgets import QApplication, QWidget
from layoutManger import initLayout

# Creates and runs the application
def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS Path Editor")
    window.resize(1280, 720) # default size, this might change
    
    initLayout(window) # create the page

    window.show()
    sys.exit(app.exec())

# allows running directly from this file
if __name__ == "__main__":
    main()
