from PySide6.QtWidgets import QSizePolicy, QWidget, QVBoxLayout
from PySide6.QtGui import QPixmap, QPainter, QPolygonF, QPen
from PySide6.QtCore import Qt, QPointF, QRectF

# Initialize the right panel, which shows the generated path
def initRightPanel(layout):
    # Creating panel
    right_panel = QWidget()
    right_layout = QVBoxLayout(right_panel)
    
    # init field image
    field_image = FieldImage(QPixmap("resources/field_background.png"))
    right_layout.addWidget(field_image, 1)
    
    return (right_panel,field_image)

# The class for the field image
# it resizes the image yuhhh
class FieldImage(QWidget):
    def __init__(self, pixmap):
        super().__init__()
        self.original_pixmap = pixmap
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setMinimumSize(100,100)
        self.setMaximumSize(720,720)
        self.control_points = [(-48,0),(-24,24),(0,0),(24,-24),(48,0)] # default control points
        self.path_points = []
        
    # draws control points over image
    def paintEvent(self, event):
        # gets field area
        area = QRectF(self.contentsRect())
        side = min(area.width(), area.height())
        field = QRectF(0,0,side,side)

        with QPainter(self) as painter:
            # creates the drawing area
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawPixmap(field, self.original_pixmap, self.original_pixmap.rect())
            
            # prepares to draw control points
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setBrush(Qt.GlobalColor.blue)
            
            curve = QPolygonF([
                QPointF(
                    field.left() + (x+72)/144 * field.width(),
                    field.top() + (72-y)/144 * field.height()
                )
                for x,y in self.path_points
            ])
            painter.save()
            painter.setPen(QPen(Qt.GlobalColor.yellow, 2))
            painter.drawPolyline(curve)
            painter.restore()
            
            # draws control points
            for x,y in self.control_points:
                px = field.left() + (x+72)/144 * field.width()
                py = field.top() + (72-y)/144 * field.height()
                painter.drawEllipse(QPointF(px, py), 5, 5)
                
                
    # gets the new control points and updates image
    def updatePath(self, points, samples):
        self.control_points = [(p.x, p.y) for p in points]
        self.path_points = [(p.x, p.y) for p in samples]
        self.update()