from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel, QGridLayout, QDoubleSpinBox, QPushButton
import cnubs_native

def initLeftPanel(layout):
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
    button.clicked.connect(generatePath)
    left_layout.addWidget(button)

    left_layout.addStretch()
    
    return left_panel

def generatePath():
    print(cnubs_native.add(2, 3))