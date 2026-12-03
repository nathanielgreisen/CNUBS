from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel

class FlaggingTab(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.createLayout()
        
    def createLayout(self):
        layout = QVBoxLayout() # create layout
        
        layout.addWidget(QLabel("Not finalized yet, use pathing tab until future release"))
        
        self.setLayout(layout)