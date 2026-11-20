from PySide6 import QtCore
from PySide6.QtWidgets import QGridLayout, QSplitter

from editor.leftPanel import initLeftPanel
from gui.rightPanel import initRightPanel

# create both panels
def initLayout(window):
    layout = QGridLayout(window) # main layout, everything fits on this grid
        
    # init the two main panels, each have their own file
    right_panel, field_image = initRightPanel(layout)
    left_panel = initLeftPanel(layout, field_image) # field_image is passed to left panel bc it needs to update

    dividePanels(layout, left_panel, right_panel)
    
    return layout, field_image

# divides the two panels and adds a splitter to move them smoothly
def dividePanels(layout, left_panel, right_panel):
    splitter = QSplitter(QtCore.Qt.Orientation.Horizontal)
    splitter.addWidget(left_panel)
    splitter.addWidget(right_panel)
    LEFT_PANEL_WIDTH = 350
    splitter.setSizes([LEFT_PANEL_WIDTH, 1280-LEFT_PANEL_WIDTH]) # this is the default widths that each panel has, this is a 1:3 ratio rn
    
    splitter.setCollapsible(0, False) # no collapse panel
    splitter.setCollapsible(1, False) # that one again huzzah

    layout.addWidget(splitter, 1, 0, 1, 2)
    layout.setRowStretch(1, 1)