from PySide6.QtCore import Qt, QRectF, QPointF, Signal
from PySide6.QtGui import QPainter, QPolygonF, QPen
from PySide6.QtWidgets import QWidget, QSizePolicy

# The class for the field image
# it resizes the image yuhhh
class FieldImage(QWidget):
    pointDragged = Signal(int, float, float)
    def __init__(self, pixmap):
        super().__init__()
        self.original_pixmap = pixmap
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setMinimumSize(100,100)
        self.setMaximumSize(720,720)
        self.control_points = [(-400,0),(-200,200),(0,0),(200,-200),(400,0)] # default control points
        self.path_points = []
        self.u_point = None
        
        self.drag_row: int | None = None
        self.drag_offset = QPointF()
        
    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            field = self.field_rect()
            for row in reversed(range(len(self.control_points))):
                center = self.to_pixel(field, *self.control_points[row])
                offset = event.position() - center
                if offset.x()**2 + offset.y()**2 <= 8 ** 2:
                    self.drag_row = row
                    self.drag_offset = offset
                    event.accept()
                    return
        super().mousePressEvent(event)
        
    def mouseMoveEvent(self, event):
        if self.drag_row is None:
            super().mouseMoveEvent(event)
            return
        
        field = self.field_rect()
        pos = event.position() - self.drag_offset
        x = (pos.x() - field.left()) / field.width() * 1200 - 600
        y = 600 - (pos.y() - field.top()) / field.height() * 1200
        self.pointDragged.emit(self.drag_row, x, y)
        event.accept()
        
    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and self.drag_row is not None:
            self.drag_row = None
            event.accept()
            return
        super().mouseReleaseEvent(event)
        
    # gets field area
    def field_rect(self):
        area = QRectF(self.contentsRect())
        side = min(area.width(), area.height())
        return QRectF(0,0,side,side) 
        
    def to_pixel(self, field, x, y):
        px = field.left() + (x+600)/1200 * field.width()
        py = field.top() + (600-y)/1200 * field.height()
        return QPointF(px, py)
    
    # draws control points over image
    def paintEvent(self, event):
        field = self.field_rect()
        with QPainter(self) as painter:
            # creates the drawing area
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawPixmap(field, self.original_pixmap, self.original_pixmap.rect())
            
            # prepares to draw control points
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setBrush(Qt.GlobalColor.blue)
            
            curve = QPolygonF([
                self.to_pixel(field, x, y)
                for x,y in self.path_points
            ])
            painter.save()
            painter.setPen(QPen(Qt.GlobalColor.yellow, 2))
            painter.drawPolyline(curve)
            painter.restore()
            
            last_point = None
            for x,y in self.control_points:
                if last_point is not None:
                    painter.setPen(QPen(Qt.GlobalColor.green, 1))
                    painter.drawLine(self.to_pixel(field, *last_point), self.to_pixel(field, x, y))
                last_point = (x,y)
            # draws control points
            for x,y in self.control_points:
                painter.drawEllipse(self.to_pixel(field, x, y), 5, 5)
                
            if self.u_point is not None:
                x,y = self.u_point
                painter.setBrush(Qt.GlobalColor.red)
                painter.drawEllipse(self.to_pixel(field, x, y), 3, 3)
                
    def updateU(self, x, y):
        self.u_point = (x,y)
        self.update()
    
    # gets the new control points and updates image
    def updatePath(self, points, samples):
        self.control_points = [(p.x, p.y) for p in points]
        self.path_points = [(p.x, p.y) for p in samples]
        self.update()