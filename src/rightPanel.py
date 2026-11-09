from PySide6.QtWidgets import QSizePolicy, QWidget, QVBoxLayout, QLabel
from PySide6.QtGui import QPixmap
from PySide6.QtCore import Qt

# Initialize the right panel, which shows the generated path
def initRightPanel(layout):
    # Creating panel
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    
    # init field image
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
        self.setMinimumSize(100,100)
        self.setMaximumSize(720,720)
        
    # overrides the default resize event bc i like mine more (it scales with the window size)
    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.setPixmap(self.original_pixmap.scaled(
            event.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation
        ))