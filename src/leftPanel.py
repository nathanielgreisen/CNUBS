from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel, QGridLayout, QDoubleSpinBox, QPushButton, QHBoxLayout, QSlider
from PySide6 import QtCore
import motion

# these are the points that will show when the program first starts
CURRENT_POINTS = [
    motion.Point(-400.0, 0.0),
    motion.Point(-200.0, 200.0),
    motion.Point(0.0, 0.0),
    motion.Point(200.0, -200.0),
    motion.Point(400.0, 0.0)
]

# Initialize the left panel, which will contain the control points
def initLeftPanel(layout, field_image):
    # create panel
    left_panel = QWidget()
    left_layout = QVBoxLayout(left_panel)
    
    addPtBtn = initPointButton(left_layout, "Add Point") # Add Point Button
    removePtBtn = initPointButton(left_layout, "Remove Point") # Remove Point Button
    
    input_grid, fields = initPointGrid(left_layout) # create the grid of inputs
    
    u_slider, u_label = initUSlider(left_layout) # create the u slider and label
    
    # show result
    result = QLabel(f"Result: 0.00, 0.00") # default display
    left_layout.addWidget(result)
    
    # refresh graphics and result
    def refresh():
        drawPath(input_grid, field_image)
        u_label.setText(f"u: {u_slider.value()/100:.2f}")
        point = generatePoint(input_grid, u_slider.value()/100)
        field_image.updateU(point.x, point.y)
        result.setText(f"Result: {point.x:.2f}, {point.y:.2f}")
        
    def set_point_from_drag(row: int, x: float, y: float):
        x_item = input_grid.itemAtPosition(row, 0)
        y_item = input_grid.itemAtPosition(row, 1)
        if x_item is None or y_item is None: return # I have to add this to get rid of red squigglies :(
            
        x_box = x_item.widget()
        y_box = y_item.widget()
        if not isinstance(x_box, QDoubleSpinBox) or not isinstance(y_box, QDoubleSpinBox): return
        
        with QtCore.QSignalBlocker(x_box), QtCore.QSignalBlocker(y_box):
            x_box.setValue(x)
            y_box.setValue(y)
            
        refresh()
        
    field_image.pointDragged.connect(set_point_from_drag)
    
    # connections
    u_slider.valueChanged.connect(refresh)
    for field in fields: field.valueChanged.connect(refresh)
    addPtBtn.clicked.connect(lambda: addPoint(input_grid, refresh))
    removePtBtn.clicked.connect(lambda: removePoint(input_grid, refresh))
    refresh() # generate the path on startup

    left_layout.addStretch()
    return left_panel

def removePoint(input_grid, refresh):
    point_count = input_grid.count() // 2
    if point_count <= 5: return # dont let user remove possible points
    
    last_row = point_count - 1
    for col in range(2):
        widget = input_grid.itemAtPosition(last_row, col).widget()
        input_grid.removeWidget(widget)
        widget.hide()
        widget.deleteLater()
        
    refresh() # refresh path

def addPoint(input_grid, refresh):
    # create a new row in the input grid
    row = input_grid.count() // 2
    for i in range(2):
        field = QDoubleSpinBox()
        field.setRange(-600.0, 600.0)
        field.setDecimals(2)
        field.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
        field.setValue(0.0)
        input_grid.addWidget(field, row, i)
        field.valueChanged.connect(refresh)
    
    refresh() # refresh the path

def initPointButton(left_layout, type):
    button = QPushButton(type)
    left_layout.addWidget(button)
    return button

def initPointGrid(left_layout):
    input_grid = QGridLayout()
    left_layout.addLayout(input_grid)
    fields = []
    
    for i in range(5):
        for j in range(2):
            field = QDoubleSpinBox()
            field.setRange(-600.0, 600.0)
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
    u_slider.setRange(0, 100)
    u_slider.setSingleStep(1)
    u_slider.setValue(50)
    u_slider.setOrientation(QtCore.Qt.Orientation.Horizontal)
    
    u_box.addWidget(u_slider)
    return u_slider, u_label

def generatePoint(input_grid: QGridLayout, u_value):
    points = readControlPoints(input_grid)
    degree = 4
    spans = len(points) - degree
    interiorKnots = [i / spans for i in range(1,spans)]
    test_knots = [0.0] * 5 + interiorKnots + [1.0] * 5
    
    point = motion.evaluateSinglePoint(points, test_knots, u_value, degree)
    return point

def drawPath(input_grid: QGridLayout, field_image):
    samples = [ # creating the samples to draw the path
        generatePoint(input_grid, i / 100.0)
        for i in range(101)
    ]
    field_image.updatePath(readControlPoints(input_grid),samples)
    
def readControlPoints(grid):
    points = [motion.Point(
                grid.itemAtPosition(row,0).widget().value(), 
                grid.itemAtPosition(row,1).widget().value()) 
              for row in range(grid.count() // 2)]
    return points