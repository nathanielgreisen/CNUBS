from PySide6.QtCore import Qt, QRectF, QPointF, Signal
from PySide6.QtGui import QColor, QPainter, QPolygonF, QPen
from PySide6.QtWidgets import QWidget, QSizePolicy
from math import cos, sin, hypot
import general.globals as globals
from motion import PreparedSpline, evaluateSinglePoint, evaluateSplineDerivative

# The class for the field image
# it resizes the image yuhhh
class FieldImage(QWidget):
    pointDragged = Signal(int, float, float)
    pointDragFinished = Signal()
    lockTargetDragged = Signal(float, float)
    def __init__(self, pixmap):
        super().__init__() 
        self.original_pixmap = pixmap # this is original image to resize
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored) # this allows image to resize in window
        self.setMinimumSize(100,100) # minimum size of the image
        self.setMaximumSize(720,720) # maximum size of the image
        self.control_points = [(-1200,0),(-600,600),(0,0),(600,-600),(1200,0)] # default control points
        self.path_points = [] # current path points
        self.u_point = None # current point at the u value
        self.currentControlPoint = None # This is the last touched control point
        self.snapping = None # this is the snapping value, None means no snapping, otherwise it is the snapping value in millimeters
        self.u_heading = None # this is the heading at any given u point
        self.spline: PreparedSpline | None = None # this is the current spline, used for drawing the path
        
        self.drag_row: int | None = None # this is the row of the control point being dragged
        self.lock_target = None # this is the lock target being dragged
        self.dragging_lock_target = False # this is whether a lock target is being dragged
        self.drag_offset = QPointF() # offset from the mouse to the center of the control point
        self.snapping_grid_visible = False # this is whether the snapping grid is visible or not
        self.flagged_u_values = []
    
    def updateFlaggedUValues(self, flagged_u_values):
        self.flagged_u_values = flagged_u_values
        self.update()

    def drawSnappingGrid(self, painter, field):
        spacing = self.snapping
        if spacing is None or not self.snapping_grid_visible:
            return
        
        half_size = 1800
        steps = int(half_size / spacing)
        
        painter.save()
        painter.setPen(QPen(QColor("#8D8D8D"), 1))
        
        for step in range(-steps, steps + 1):
            coord = step * spacing
            painter.drawLine(
                self.to_pixel(field, coord, -half_size),
                self.to_pixel(field, coord, half_size)
            )
            painter.drawLine(
                self.to_pixel(field, -half_size, coord),
                self.to_pixel(field, half_size, coord)
            )
        painter.restore()
    
    
    def setSnappingGridVisible(self, visible):
        self.snapping_grid_visible = visible
        self.update() # update image
    
    # if the left mouse button is pressed, check if a control point is at same coordinate
    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and globals.currentViewMode == "Pathing":
            field = self.field_rect()
            if self.lock_target is not None:
                center = self.to_pixel(field, *self.lock_target)
                offset = event.position() - center
                if offset.x() ** 2 + offset.y() ** 2 <= 8 ** 2:
                    self.dragging_lock_target = True
                    self.drag_offset = offset
                    event.accept()
                    return
            for row in reversed(range(len(self.control_points))): # reverse because we want topmost control point to be dragged
                center = self.to_pixel(field, *self.control_points[row])
                offset = event.position() - center
                if offset.x()**2 + offset.y()**2 <= 8 ** 2: # check offset from center of control point, if valid then now dragging point
                    self.drag_row = row
                    self.drag_offset = offset
                    self.currentControlPoint = row
                    self.update() # update the image to show the selected control point
                    event.accept()
                    return
                else: # didnt click on a control point
                    self.currentControlPoint = None
                    self.update() # update the image to show no control point selected
        super().mousePressEvent(event)
        
    # if the mouse is moved while dragging a control point, emit new coordinates
    def mouseMoveEvent(self, event):
        if self.drag_row is None and not self.dragging_lock_target:
            super().mouseMoveEvent(event)
            return
        
        field = self.field_rect()
        pos = event.position() - self.drag_offset
        x = (pos.x() - field.left()) / field.width() * 3600 - 1800
        y = 1800 - (pos.y() - field.top()) / field.height() * 3600
        
        snapVal = self.snapping # round to nearest snapping value if snapping is enabled
        if snapVal is not None:
            x = round(x / snapVal) * snapVal
            y = round(y / snapVal) * snapVal
        if self.dragging_lock_target: # drag lock target
            self.lockTargetDragged.emit(x, y)
        else: # drag control point
            self.pointDragged.emit(self.drag_row, x, y)
        event.accept()
        
    # if holding control point or lock target and let go, release point
    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            if self.dragging_lock_target or self.drag_row is not None:
                finished_point_drag = self.drag_row is not None
                self.dragging_lock_target = False
                self.drag_row = None

                if finished_point_drag:
                    self.pointDragFinished.emit()

                event.accept()
                return

        super().mouseReleaseEvent(event)
        
    def setSnapping(self, index):
        match index:
            case 0:
                self.snapping = None
            case 1: # full tile
                self.snapping = 600.0
            case 2: # half tile
                self.snapping = 300.0
            case 3: # 1/4 tile
                self.snapping = 150.0
            case 4: # 1/8 tile
                self.snapping = 75.0
            case 5: # 1/16 tile, might remove if its too small ngl
                self.snapping = 37.5
            case _: # i dont think this should ever happen hopefully?
                self.snapping = None
        self.update() # update image
        
    # gets field area
    def field_rect(self):
        area = QRectF(self.contentsRect())
        side = min(area.width(), area.height())
        return QRectF(0,0,side,side) 
        
    # for converting field coordinates to pixel coordinates
    def to_pixel(self, field, x, y):
        px = field.left() + (x+1800)/3600 * field.width()
        py = field.top() + (1800-y)/3600 * field.height()
        return QPointF(px, py)
    
    # draws control points over image
    def paintEvent(self, event):
        field = self.field_rect()
        with QPainter(self) as painter:
            # creates the drawing area
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawPixmap(field, self.original_pixmap, self.original_pixmap.rect())
            self.drawSnappingGrid(painter, field) # draws the snapping grid if it is enabled
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            
            # this section draws the path curve
            curve = QPolygonF([ # calculates the curve
                self.to_pixel(field, x, y)
                for x,y in self.path_points
            ])
            painter.save()
            curve_pen = QPen(QColor("#2196F3"), 4)
            curve_pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            curve_pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            painter.setPen(curve_pen)
            painter.drawPolyline(curve)
            painter.setPen(Qt.PenStyle.NoPen) # remove pen after drawing
            painter.restore()
            
            if globals.currentViewMode == "Pathing":
                # draws the STRAIGHT lines between control points
                last_point = None 
                for x,y in self.control_points:
                    if last_point is not None:
                        pen = QPen()
                        pen.setColor(QColor("#78909C")) 
                        pen.setStyle(Qt.PenStyle.DashLine)
                        pen.setWidth(2)
                        painter.setPen(pen)
                        painter.drawLine(self.to_pixel(field, *last_point), self.to_pixel(field, x, y))
                        painter.setPen(Qt.PenStyle.NoPen) # remove pen after drawing
                    last_point = (x,y)
                
                # draws control points
                for row, (x, y) in enumerate(self.control_points):
                    center = self.to_pixel(field, x, y)
                    color = QColor("#FF9800")

                    if row == self.currentControlPoint:
                        painter.setPen(QPen(QColor(255, 235, 59, 220), 4))
                        painter.setBrush(Qt.BrushStyle.NoBrush)
                        painter.drawEllipse(center, 10, 10)

                    painter.setPen(QPen(QColor("#FFFFFF"), 2))
                    painter.setBrush(color)
                    painter.drawEllipse(center, 6, 6)
                    
                # draws the current u value
                if self.u_point is not None:
                    center = self.to_pixel(field, *self.u_point)
                    color = QColor("#FF4081")

                    # draws the heading arrow if u_heading is not None
                    if self.u_heading is not None:
                        direction = QPointF(cos(self.u_heading), - sin(self.u_heading))
                        side = QPointF(-direction.y(), direction.x())
                        tip = center + direction * 30
                        head_base = tip - direction * 7

                        painter.setPen(QPen(color, 2))
                        painter.drawLine(center, tip)
                        painter.drawLine(tip, head_base + side * 4)
                        painter.drawLine(tip, head_base - side * 4)

                    painter.setPen(QPen(QColor("#FFFFFF"), 2))
                    painter.setBrush(color)
                    painter.drawEllipse(center, 5, 5)
                
                # draws the lock target if it is not None
                if self.lock_target is not None:
                    center = self.to_pixel(field, *self.lock_target)
                    painter.setPen(QPen(QColor("#FFFFFF"), 2))
                    painter.setBrush(QColor("#00ACC1"))
                    painter.drawEllipse(center, 6, 6)
            else: # Flagging mode
                # Draws the flagged u values as perpendicular lines to the path
                if self.flagged_u_values and self.spline is not None:
                    spline = self.spline
                    pen = QPen()
                    pen.setColor(QColor("#FF9800"))
                    pen.setWidth(3)
                    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                    painter.setPen(pen)
                    
                    # draw the perpendicular lines for each flagged u value
                    for u_tick in self.flagged_u_values: 
                        u = u_tick / 100
                        finalPoint = evaluateSinglePoint(spline, u)
                        derivative = evaluateSplineDerivative(spline, u)
                        # display perpendicular line
                        
                        # normalize
                        tx, ty = derivative.x, -derivative.y
                        length = hypot(tx, ty)
                        if length <= 1e-9:
                            continue
                        
                        center = self.to_pixel(field, finalPoint.x, finalPoint.y)
                        offset = QPointF(-ty / length, tx / length) * 10 # 10 is length of line on each side
                        painter.drawLine(center - offset, center + offset)
    
    # updating the current u value and redrawing image
    def updateU(self, x, y, heading = None):
        self.u_point = (x,y)
        self.u_heading = heading
        self.update()
        
    def set_lock_target(self, target):
        if target is None:
            self.dragging_lock_target = False

        if self.lock_target != target:
            self.lock_target = target
            self.update()
    
    # gets the new control points and updates image
    def updatePath(self, points, samples, spline: PreparedSpline):
        self.spline = spline
        self.control_points = [(p.x, p.y) for p in points]
        self.path_points = [(p.x, p.y) for p in samples]
        self.update()
