from PySide6.QtWidgets import QHBoxLayout, QScrollArea, QSizePolicy, QWidget, QVBoxLayout, QLabel, QPushButton, QDoubleSpinBox, QToolButton
from PySide6.QtCore import Qt

class FlaggingTab(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.flags = {}
        self.usedUValues = []
        self.scrollLayout = None
        self.createLayout()
        
    def createFlag(self, u_value):
        if u_value in self.usedUValues: # prevent multiple flags at the same u value
            return
        
        self.usedUValues.append(u_value)
        flag = QToolButton()
        flag.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        flagLayout = QHBoxLayout()
        flag.setLayout(flagLayout)
        uLabel = QLabel(f"u = {u_value}")
        uLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        flagLabel = QLabel("0 Flag(s)")
        flagLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        flagLayout.addWidget(uLabel)
        flagLayout.addStretch()
        flagLayout.addWidget(flagLabel)
        
        flagLayout.setContentsMargins(10, 6, 10, 6)
        flag.setMinimumHeight(flagLayout.sizeHint().height())
        
        if self.scrollLayout is not None: 
            self.scrollLayout.insertWidget(self.scrollLayout.count() - 1, flag)
        
    def createLayout(self):
        layout = QVBoxLayout() # create main layout
        layout.addWidget(QLabel("<h3>Not finalized yet!</h3>\n<h4>There is no real functionality to this page,</h4>\n<h4>use pathing page instead.</h4>"))
        
        # Flag button and input
        flagButtonBox = QHBoxLayout() # horiz layout
        addFlagButton = QPushButton("Add Flag at u =") # flag button
        flagButtonBox.addWidget(addFlagButton) # add flag button to horiz layout
        flagInput = QDoubleSpinBox() # flag input
        flagInput.setRange(0.0, 1.0) # set range
        flagInput.setValue(0.50) # set default value
        flagInput.setDecimals(2) # set number of decimal places
        flagInput.setSingleStep(0.01) # set single step
        flagButtonBox.addWidget(flagInput) # add flag input to horiz layout
        layout.addLayout(flagButtonBox) # add horiz layout to main layout
        addFlagButton.clicked.connect(lambda: self.createFlag(flagInput.value()))
        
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
        
    