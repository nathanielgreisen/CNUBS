from PySide6.QtWidgets import QComboBox, QWidget, QVBoxLayout, QLabel, QGridLayout, QDoubleSpinBox, QPushButton, QHBoxLayout, QSlider
from PySide6 import QtCore
from motion import ConstantHeadingSetting, LinearHeadingSetting, Point, PreparedSpline, evaluateSinglePoint, evaluateSplineDerivative, tangentHeading, TangentHeadingSetting, lockHeading, LockHeadingSetting
from editor.HeadingEditor import HeadingEditor
from general import globals

# these are the points that will show when the program first starts
CURRENT_POINTS = [
    Point(-1200.0, 0.0),
    Point(-600.0, 600.0),
    Point(0.0, 0.0),
    Point(600.0, -600.0),
    Point(1200.0, 0.0)
]

# TODO: Refactor this page and turn it into a class
# Initialize the left panel, which will contain the control points
def initPathingTab():
    # create panel
    left_panel = QWidget()
    left_layout = QVBoxLayout(left_panel)
    
    addPtBtn = initPointButton(left_layout, "Add Point") # Add Point Button
    removePtBtn = initPointButton(left_layout, "Remove Point") # Remove point Button
    
    snappingDropDown = initSnappingDropDown(left_layout) # create the snapping dropdown
    
    input_grid, fields = initPointGrid(left_layout) # create the grid of inputs
    
    u_slider, u_label, u_play = initUSlider(left_layout) # create the u slider and label
    
    initial_points, initial_knots = read_spline_inputs(input_grid)
    spline = PreparedSpline(initial_points, initial_knots)
    
    def tangent_at_u(u, offset_degrees=0.0):
        return tangentAtU(spline, u, offset_degrees)
    
    def lock_at_u(u, target_x, target_y):
        position = evaluateSinglePoint(spline, u)
        target = Point(target_x, target_y)

        try:
            return lockHeading(LockHeadingSetting(target), position)
        except ValueError:
            return None

    headingEditor = HeadingEditor(tangent_at_u, lock_at_u) # create the heading editor
    left_layout.addWidget(headingEditor) # add the heading editor to the left layout
    
    def update_active_path():
        globals.active_path = None# clear old val
        
        # we dont want more than one segment yet
        if len(headingEditor.segments) != 1:
            return
        
        segment = headingEditor.segments[0]
        start = headingEditor.starting_heading(0)
        
        if segment["type"] == "Constant":
            heading = ConstantHeadingSetting(start)
        elif segment["type"] == "Linear":
            end = headingEditor.ending_heading(0)
            if end is None:
                return
            heading = LinearHeadingSetting(start, end)
        else:
            return
        
        globals.active_path = (spline, heading) # set the active path to current path w/ heading
    
    # show result
    result = QLabel(f"Result: 0.00, 0.00") # default display
    left_layout.addWidget(result)
    
    # refresh graphics and result
    def refresh_u():
        u = u_slider.value() / 1000
        point = evaluateSinglePoint(spline, u)
        heading = headingEditor.heading_at_u(u)

        field = globals.get_field_image()
        field.updateU(point.x, point.y, heading)

        if field.drag_row is None:
            u_label.setText(f"u: {u:.2f}")
            result.setText(f"Result: {point.x:.2f}, {point.y:.2f}")

    def refresh_path_view(points):
        update_active_path()
        drawPath(points, spline)

        if globals.get_field_image().drag_row is None:
            headingEditor.refresh_settings()

        refresh_u()

    def finish_point_drag():
        headingEditor.refresh_settings()
        refresh_u()

    def refresh():
        nonlocal spline
        points, knots = read_spline_inputs(input_grid)
        spline = PreparedSpline(points, knots)
        refresh_path_view(points)
        
    def set_point_from_drag(row: int, x: float, y: float):
        x_item = input_grid.itemAtPosition(row, 0)
        y_item = input_grid.itemAtPosition(row, 1)
        if x_item is None or y_item is None: return # I have to add this to get rid of red squigglies :(
            
        x_box = x_item.widget()
        y_box = y_item.widget()
        if not isinstance(x_box, QDoubleSpinBox) or not isinstance(y_box, QDoubleSpinBox): return
        
        previous = (x_box.value(), y_box.value())

        with QtCore.QSignalBlocker(x_box), QtCore.QSignalBlocker(y_box):
            x_box.setValue(x)
            y_box.setValue(y)

        if (x_box.value(), y_box.value()) != previous:
            refresh()
    
    def refresh_lock_target():
        globals.get_field_image().set_lock_target(headingEditor.selected_lock_target())

    def move_lock_target(x, y):
        if headingEditor.selected_lock_target() is None:
            return

        row = headingEditor.table.currentRow()
        start_u = headingEditor.segments[row - 1]["end_u"]
        end_u = headingEditor.segments[row]["end_u"]
        u = u_slider.value() / 1000

        inside_lock = start_u <= u < end_u
        at_path_end = u == end_u == 1.0

        if not (inside_lock or at_path_end):
            with QtCore.QSignalBlocker(u_slider):
                u_slider.setValue(round(start_u * 1000))

        headingEditor.move_lock_target(x, y)

    headingEditor.table.currentCellChanged.connect(refresh_lock_target)
    headingEditor.segmentsChanged.connect(refresh_lock_target)
    headingEditor.segmentsChanged.connect(update_active_path)
    globals.get_field_image().lockTargetDragged.connect(move_lock_target)
    globals.get_field_image().pointDragFinished.connect(finish_point_drag)
    refresh_lock_target()
    
    # handle all of the connections
    handleConnections(headingEditor, u_play, u_slider, input_grid, refresh, refresh_u, set_point_from_drag, fields, addPtBtn, removePtBtn, snappingDropDown)
    refresh_path_view(initial_points) # draw the initial path

    left_layout.addStretch()
    return left_panel

# creates the snapping dropdown and returns it
def initSnappingDropDown(left_layout):
    h_box = QHBoxLayout()
    left_layout.addLayout(h_box)
    snapping_label = QLabel("Snapping:")
    h_box.addWidget(snapping_label)
    
    snapping_dropdown = QComboBox()
    snapping_dropdown.addItems(["None", "Full Tile", "1/2 Tile", "1/4 Tile", "1/8 Tile", "1/16 Tile"])
    h_box.addWidget(snapping_dropdown)
    
    return snapping_dropdown

# HOLY COOKED i severely need to make this look better
def handleConnections(headingEditor, u_play, u_slider, input_grid, refresh, refresh_u, set_point_from_drag, fields, addPtBtn, removePtBtn, snappingDropDown):
    animation = createAnimations(u_slider, u_play) # create u animation
    headingEditor.segmentsChanged.connect(refresh_u) # refresh u when the heading segments change
    headingEditor.segmentsChanged.connect(headingEditor.refresh_settings) # refresh the heading editor when the segments change
    u_play.clicked.connect(lambda: handle_u_play(u_play, u_slider, animation)) # play and pause u slider button
    globals.get_field_image().pointDragged.connect(set_point_from_drag) # update the control point when it is dragged
    addPtBtn.clicked.connect(lambda: addPoint(input_grid, refresh, globals.get_field_image())) # add point button
    removePtBtn.clicked.connect(lambda: removePoint(input_grid, refresh, globals.get_field_image())) # remove point button
    snappingDropDown.currentIndexChanged.connect(lambda: globals.get_field_image().setSnapping(snappingDropDown.currentIndex())) # set snapping
    u_slider.valueChanged.connect(refresh_u) # refresh u when the slider is moved
    for field in fields: field.valueChanged.connect(refresh) # refresh path when controlpoint move

# Creates the animation for u slider
def createAnimations(u_slider, u_play):
    animation = QtCore.QPropertyAnimation(u_slider, b"value", u_play)
    animation.setEasingCurve(QtCore.QEasingCurve.Type.Linear)
    animation.finished.connect(lambda: u_play.setText("Play"))
    return animation

# This function "plays" the u slider by moving it from 0 to 1
# It takes around 5 seconds
def handle_u_play(u_play, u_slider, animation):
    TOTAL_DURATION = 4000 # 4 seconds
    # checks if we are currently playing
    if animation.state() == QtCore.QAbstractAnimation.State.Running:
        animation.stop()
        u_play.setText("Play")
        return

    # if the slider is at the maximum, set it to the minimum
    if u_slider.value() == u_slider.maximum():
        u_slider.setValue(u_slider.minimum())

    # equation for how much is left
    remaining = (
        (u_slider.maximum() - u_slider.value())
        / (u_slider.maximum() - u_slider.minimum())
    )

    # play animation
    animation.setStartValue(u_slider.value())
    animation.setEndValue(u_slider.maximum())
    animation.setDuration(max(1, round(TOTAL_DURATION * remaining)))
    u_play.setText("Stop")
    animation.start()
    

def removePoint(input_grid, refresh, field_image):
    point_count = input_grid.count() // 2
    if point_count <= 5:
        return

    selected = field_image.currentControlPoint
    row = point_count - 1  # Remove the last point if nothing is selected
    if selected is not None and 0 <= selected < point_count:
        row = selected

    for col in range(2):
        widget = input_grid.itemAtPosition(row, col).widget()
        input_grid.removeWidget(widget)
        widget.hide()
        widget.deleteLater()

    for old_row in range(row + 1, point_count):
        for col in range(2):
            widget = input_grid.itemAtPosition(old_row, col).widget()
            input_grid.removeWidget(widget)
            input_grid.addWidget(widget, old_row - 1, col)

    field_image.currentControlPoint = None
    refresh()

def addPoint(input_grid, refresh, field_image):
    # create a new row in the input grid
    point_count = input_grid.count() // 2
    selected = field_image.currentControlPoint

    row = point_count  # Append if there is no valid selection
    new_x, new_y = 0.0, 0.0  # Default values if no valid selection
    if selected is not None and 0 <= selected < point_count:
        row = selected + 1
        
        # calculate new point coords, its just the average of current and next point
        if selected + 1 < point_count:
            x1 = input_grid.itemAtPosition(selected, 0).widget().value()
            y1 = input_grid.itemAtPosition(selected, 1).widget().value()
            x2 = input_grid.itemAtPosition(selected + 1, 0).widget().value()
            y2 = input_grid.itemAtPosition(selected + 1, 1).widget().value()
            new_x = (x1 + x2) / 2
            new_y = (y1 + y2) / 2
        else:
            new_x = input_grid.itemAtPosition(selected, 0).widget().value() + 50
            new_y = input_grid.itemAtPosition(selected, 1).widget().value() + 50
            
    # shift all rows below the new row down by 1
    for old_row in range(point_count - 1, row - 1, -1):
            for col in range(2):
                widget = input_grid.itemAtPosition(old_row, col).widget()
                input_grid.removeWidget(widget)
                input_grid.addWidget(widget, old_row + 1, col)
        
    # add the two new spin boxes for the new point
    for i in range(2):
        field = QDoubleSpinBox()
        field.setRange(-1800.0, 1800.0)
        field.setDecimals(2)
        field.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
        field.setValue(0.0)
        field.setValue(new_x if i == 0 else new_y)
        input_grid.addWidget(field, row, i)
        field.valueChanged.connect(refresh)
        
    field_image.currentControlPoint = row # this makes the new point the added point, comment to remove
    
    refresh() # refresh the path

# initialize button that adds or removes a control point
def initPointButton(left_layout, type):
    button = QPushButton(type)
    left_layout.addWidget(button)
    return button

# initialize the grid of control points
def initPointGrid(left_layout):
    input_grid = QGridLayout()
    left_layout.addLayout(input_grid)
    fields = []
    
    for i in range(5):
        for j in range(2):
            field = QDoubleSpinBox()
            field.setRange(-1800.0, 1800.0)
            field.setDecimals(2)
            field.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
            field.setValue(CURRENT_POINTS[i].x if j == 0 else CURRENT_POINTS[i].y)
            input_grid.addWidget(field, i, j)
            fields.append(field)
            
    return input_grid, fields

def initUSlider(left_layout):
    # create a layout and label for the slider
    u_box = QHBoxLayout()
    left_layout.addLayout(u_box)
    u_label = QLabel("u: 0.50")
    u_box.addWidget(u_label)

    # create the slider
    u_slider = QSlider()
    u_slider.setRange(0, 1000)
    u_slider.setSingleStep(1)
    u_slider.setValue(500)
    u_slider.setOrientation(QtCore.Qt.Orientation.Horizontal)
    
    u_box.addWidget(u_slider)
    
    u_play = QPushButton("Play")
    u_box.addWidget(u_play)
    
    return u_slider, u_label, u_play

def read_spline_inputs(input_grid):
    points = readControlPoints(input_grid)
    degree = 4
    spans = len(points) - degree
    interiorKnots = [i / spans for i in range(1,spans)]
    knots = [0.0] * 5 + interiorKnots + [1.0] * 5
    return points, knots

def tangentAtU(spline, u, offset_degrees=0.0):
    derivative = evaluateSplineDerivative(spline, u)
    try:
        return tangentHeading(
            TangentHeadingSetting(offset_degrees),
            derivative.x,
            derivative.y
        )
    except ValueError:
        return None

def drawPath(points, spline: PreparedSpline):
    samples = [evaluateSinglePoint(spline, i / 200.0) for i in range(201)]
    globals.get_field_image().updatePath(points, samples, spline)
    
def readControlPoints(grid):
    points = [Point(
                grid.itemAtPosition(row,0).widget().value(), 
                grid.itemAtPosition(row,1).widget().value()) 
              for row in range(grid.count() // 2)]
    return points