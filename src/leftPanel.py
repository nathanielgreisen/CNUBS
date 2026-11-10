from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel, QGridLayout, QDoubleSpinBox, QPushButton, QHBoxLayout, QSlider
from PySide6 import QtCore
import motion

# these are the points that will show when the program first starts
DEFAULT_POINTS = [
    motion.Point(-48.0, 0.0),
    motion.Point(-24.0, 24.0),
    motion.Point(0.0, 0.0),
    motion.Point(24.0, -24.0),
    motion.Point(48.0, 0.0)
]

# Initialize the left panel, which will contain the control points
def initLeftPanel(layout, field_image):
    # create panel
    left_panel = QWidget()
    left_layout = QVBoxLayout(left_panel)
    
    input_grid = initPointGrid(left_layout) # create the grid of inputs

    # generate path button TODO: REMOVE THIS LATER HOPEFULLY
    button = QPushButton("Generate path")
    left_layout.addWidget(button)
    
    u_slider, u_label = initUSlider(left_layout) # create the u slider and label
    
    # show result
    result = QLabel(f"Result: 0.00, 0.00") # default display
    left_layout.addWidget(result)
    
    # connections
    u_slider.valueChanged.connect(lambda: u_label.setText(f"u: {u_slider.value() / 100.0:.2f}"))
    button.clicked.connect(lambda: generatePath(result, input_grid, u_slider, field_image))

    left_layout.addStretch()
    return left_panel

def initPointGrid(left_layout):
    input_grid = QGridLayout()
    left_layout.addLayout(input_grid)
    for i in range(5):
        for j in range(2):
            field = QDoubleSpinBox()
            field.setRange(-72.0, 72.0)
            field.setDecimals(2)
            field.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
            field.setValue(DEFAULT_POINTS[i].x if j == 0 else DEFAULT_POINTS[i].y)
            input_grid.addWidget(field, i, j)
            
    return input_grid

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

def generatePath(label, input_grid: QGridLayout, u_slider: QSlider, field_image):
    points = readControlPoints(input_grid)
    test_knots = [0,0,0,0,0,1,1,1,1,1] # this needs to be made dynamic later
    u = u_slider.value() / 100.0
        
    samples = [ # creating the samples to draw the path
        motion.evaluateSinglePoint(points, test_knots, i / 100.0)
        for i in range(101)
    ]
    field_image.updatePath(points,samples)

    # calculate and display u value
    point = motion.evaluateSinglePoint(points, test_knots, u)
    label.setText(f"Result: {point.x:.2f}, {point.y:.2f}")
    
def readControlPoints(grid):
    points = [motion.Point(
                grid.itemAtPosition(row,0).widget().value(), 
                grid.itemAtPosition(row,1).widget().value()) 
              for row in range(5)]
    return points