import sys
from PySide6 import QtCore
from PySide6.QtWidgets import QApplication, QLabel, QWidget, QGridLayout, QDoubleSpinBox, QSplitter, QVBoxLayout, QPushButton


def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS")
    window.resize(1280, 720) # default size, this might change

    layout = QGridLayout(window) # main layout

    left_panel = QWidget()
    left_layout = QVBoxLayout(left_panel)
    left_layout.addWidget(QLabel("Path inputs"))

    input_grid = QGridLayout()
    left_layout.addLayout(input_grid)
    for i in range(5):
        for j in range(2):
            field = QDoubleSpinBox()
            field.setRange(-72.0, 72.0)
            input_grid.addWidget(field, i, j)

    button = QPushButton("Generate path")
    button.clicked.connect(lambda: print("buh"))
    left_layout.addWidget(button)

    left_layout.addStretch()

    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    right_layout.addWidget(QLabel("Path preview"))
    right_layout.addStretch()

    splitter = QSplitter(QtCore.Qt.Orientation.Horizontal)
    splitter.addWidget(left_panel)
    splitter.addWidget(right_panel)
    splitter.setSizes([320, 960])

    layout.addWidget(splitter, 1, 0, 1, 2)
    layout.setRowStretch(1, 1)

    window.show()
    sys.exit(app.exec())
    

if __name__ == "__main__":
    main()