import editor.pathingTab as path
import editor.flaggingTab as flag
from PySide6.QtWidgets import QTabWidget, QMessageBox
import general.globals as globals

# initialize the left panel
def initLeftPanel(field_image):
    tabs = QTabWidget()
    
    # Init the tabs
    pathingTab = path.initPathingTab(field_image) # index 0 i think
    flaggingTab = flag.initFlaggingTab() # index 1
        
    # add the tabs
    tabs.addTab(pathingTab, "Pathing")
    tabs.addTab(flaggingTab, "Flagging")
    
    # connections
    tabs.currentChanged.connect(lambda: updateTab(tabs))
    
    return tabs

# This changes the currently set tab mode
def updateTab(tabs: QTabWidget):
    tabIndex = tabs.currentIndex()
    tabTitle = tabs.tabText(tabIndex)
    globals.currentViewMode = tabTitle
    