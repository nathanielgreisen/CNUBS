from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel

def initFlaggingTab(field_image):
    tab2, tab2_layout = QWidget(), QVBoxLayout()
    tab2_layout.addWidget(QLabel("Content for Tab 2"))
    tab2.setLayout(tab2_layout)
    
    return tab2