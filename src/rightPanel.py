from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel

def initRightPanel(layout):
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    right_layout.addWidget(QLabel("Path preview"))
    right_layout.addStretch()
    
    return right_panel