from PySide6 import QtCore
from PySide6.QtWidgets import QGridLayout, QSplitter

from leftPanel import initLeftPanel
from rightPanel import initRightPanel

def initLayout(window):
    layout = QGridLayout(window) # main layout, everything fits on this grid
        
    # init the two main panels, each have their own file
    left_panel = initLeftPanel(layout) 
    right_panel = initRightPanel(layout)

    dividePanels(layout, left_panel, right_panel)
    
    return layout
    
def dividePanels(layout, left_panel, right_panel):
    splitter = QSplitter(QtCore.Qt.Orientation.Horizontal)
    splitter.addWidget(left_panel)
    splitter.addWidget(right_panel)
    splitter.setSizes([320, 960])

    layout.addWidget(splitter, 1, 0, 1, 2)
    layout.setRowStretch(1, 1)