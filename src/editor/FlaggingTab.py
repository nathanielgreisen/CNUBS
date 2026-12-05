from PySide6.QtWidgets import QFormLayout, QGroupBox, QHBoxLayout, QScrollArea, QSizePolicy, QWidget, QVBoxLayout, QLabel, QPushButton, QDoubleSpinBox, QToolButton,QComboBox
from PySide6.QtCore import Qt
import general.globals as globals

class FlaggingTab(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.scrollLayout = None
        self.createLayout()
        
    def createFlag(self, uDict, type):
        flagLabel = self.findChild(QLabel, f"flagLabel_{uDict}")
        
        if flagLabel:
            currentNum = int(flagLabel.text().split()[0])
            flagLabel.setText(f"{currentNum + 1} Flag(s)")
        
        
    def createFlagBox(self, uDict):
        flagBox = QGroupBox()
        flagBox.setObjectName(f"flagBox_{uDict}")
        flagBox.setVisible(False)
        flagSettingsLayout = QFormLayout()
        flagBox.setLayout(flagSettingsLayout)
        
        addFlagButton = QPushButton("Add Flag")
        flagSettingsLayout.addRow(addFlagButton)
        addFlagButton.setCheckable(True)
        
        
        createFlagButtonBox = QGroupBox()
        createFlagButtonBoxLayout = QVBoxLayout()
        createFlagButtonBox.setLayout(createFlagButtonBoxLayout)
        
        createFunctionFlagButton = QPushButton("V5 Function")
        createHeadingFlagButton = QPushButton("Heading")
        createFlagButtonBoxLayout.addWidget(createFunctionFlagButton)
        createFlagButtonBoxLayout.addWidget(createHeadingFlagButton)
        
        createFlagButtonBox.setVisible(False)
        addFlagButton.toggled.connect(createFlagButtonBox.setVisible)
        createFunctionFlagButton.clicked.connect(lambda: self.createFlag(uDict, "function"))
        createHeadingFlagButton.clicked.connect(lambda: self.createFlag(uDict, "heading"))
        
        flagSettingsLayout.addRow(createFlagButtonBox)
        
        return flagBox
        
    def createMarker(self, u_value):
        uDict = round(u_value*100)
        if globals.flags.get(uDict): # look to see if it already exists
            return
        
        # createMarker main implementation
        globals.flags[uDict] = { # create the new flag and add it
            "heading": None,
            "functions": []
        }
        
        
        # createMarker Layout
        marker = QToolButton()
        marker.setObjectName(f"marker_{uDict}")
        marker.setCheckable(True)
        marker.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        markerLayout = QHBoxLayout()
        marker.setLayout(markerLayout)
        uLabel = QLabel(f"u = {u_value}")
        uLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        flagLabel = QLabel("0 Flag(s)")
        flagLabel.setObjectName(f"flagLabel_{uDict}")
        flagLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        markerLayout.addWidget(uLabel)
        markerLayout.addStretch()
        markerLayout.addWidget(flagLabel)
        
        markerLayout.setContentsMargins(10, 6, 10, 6)
        marker.setMinimumHeight(markerLayout.sizeHint().height())
        
        flag = self.createFlagBox(uDict)
        marker.toggled.connect(flag.setVisible)
        
        if self.scrollLayout is not None: 
            self.scrollLayout.insertWidget(self.scrollLayout.count() - 1, marker)
            self.scrollLayout.insertWidget(self.scrollLayout.count() - 1, flag)
        
    def createLayout(self):
        layout = QVBoxLayout() # create main layout
        layout.addWidget(QLabel("<h3>Not finalized yet!</h3>\n<h4>There is no real functionality to this page,</h4>\n<h4>use pathing page instead.</h4>"))
        
        # Flag button and input
        flagButtonBox = QHBoxLayout() # horiz layout
        addFlagButton = QPushButton("Add Marker at u =") # flag button
        flagButtonBox.addWidget(addFlagButton) # add flag button to horiz layout
        flagInput = QDoubleSpinBox() # flag input
        flagInput.setRange(0.0, 1.0) # set range
        flagInput.setValue(0.50) # set default value
        flagInput.setDecimals(2) # set number of decimal places
        flagInput.setSingleStep(0.01) # set single step
        flagButtonBox.addWidget(flagInput) # add flag input to horiz layout
        layout.addLayout(flagButtonBox) # add horiz layout to main layout
        addFlagButton.clicked.connect(lambda: self.createMarker(flagInput.value()))
        
        # Set up scroll area
        scrollArea = QScrollArea()
        scrollWidget = QWidget()
        self.scrollLayout = QVBoxLayout()
        scrollArea.setWidgetResizable(True)
        scrollArea.setWidget(scrollWidget)
        scrollWidget.setLayout(self.scrollLayout)
        self.scrollLayout.addStretch()
        
        
        layout.addWidget(scrollArea)
        
        self.setLayout(layout)
        