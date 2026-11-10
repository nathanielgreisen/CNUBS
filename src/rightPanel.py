from PySide6.QtWidgets import QSizePolicy, QWidget, QVBoxLayout
from PySide6.QtGui import QPixmap, QPainter, QPolygonF, QPen
from PySide6.QtCore import Qt, QPointF, QRectF
import fieldImage

# Initialize the right panel, which shows the generated path
def initRightPanel(layout):
    # Creating panel
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    
    # init field image
    field_image = fieldImage.FieldImage(QPixmap("resources/field_background.png"))
    right_layout.addWidget(field_image, 1)
    
    return (right_panel,field_image)

