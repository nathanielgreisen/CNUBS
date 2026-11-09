import sys
from PySide6 import QtCore
from PySide6.QtWidgets import QApplication, QLabel, QWidget, QGridLayout, QDoubleSpinBox, QSplitter, QVBoxLayout, QPushButton
from layoutManger import initLayout

def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS")
    window.resize(1280, 720) # default size, this might change
    
    initLayout(window) # create the page

    window.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()