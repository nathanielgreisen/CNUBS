from PySide6.QtWidgets import QWidget, QVBoxLayout
from PySide6.QtGui import QPixmap
from gui.FieldImage import FieldImage
from general.resourcePaths import resource_path
import general.globals as globals

# Initialize the right panel, which shows the generated path
def initRightPanel():
    # Creating panel
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    
    # init field image
    field_image = FieldImage(QPixmap(resource_path("field_background.png")))
    globals.fieldImageRef = field_image # this makes it so it can be used anywhere
    
    right_layout.addWidget(field_image, 1)
    
    return (right_panel)

