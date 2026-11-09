from PySide6.QtWidgets import QSizePolicy, QWidget, QVBoxLayout, QLabel
from PySide6.QtGui import QPixmap
from PySide6.QtCore import Qt

# Initialize the right panel, which shows the generated path
def initRightPanel(layout):
    # Creating panel
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    right_layout.addWidget(QLabel("Path preview"))
    right_layout.addStretch()
    
    field_image = FieldImage(QPixmap("resources/field_background.png"))
    right_layout.addWidget(field_image, 1)
    
    return right_panel

# The class for the field image
# it resizes the image yuhhh
class FieldImage(QLabel):
    def __init__(self, pixmap):
        super().__init__()
        self.original_pixmap = pixmap
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setMinimumSize(240,240)
        self.setMaximumSize(720,720)
        
    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.setPixmap(self.original_pixmap.scaled(
            event.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation
        ))