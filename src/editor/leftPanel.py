import editor.pathingTab as path
import editor.FlaggingTab as flag
from PySide6.QtWidgets import QTabWidget, QVBoxLayout, QWidget
import general.globals as globals

# initialize the left panel
def initLeftPanel():
    leftPanel = QWidget()
    leftLayout = QVBoxLayout(leftPanel)
    leftLayout.setContentsMargins(0, 0, 9, 0)
    
    tabs = QTabWidget()
    
    # Init the tabs
    pathingTab = path.initPathingTab() # index 0 i think
    flaggingTab = flag.FlaggingTab(leftPanel) # index 1
        
    # add the tabs
    tabs.addTab(pathingTab, "Pathing")
    tabs.addTab(flaggingTab, "Flagging")
    
    # connections
    tabs.currentChanged.connect(lambda: updateTab(tabs))
    
    leftLayout.addWidget(tabs)
    
    return leftPanel

# This changes the currently set tab mode
def updateTab(tabs: QTabWidget):
    tabIndex = tabs.currentIndex()
    tabTitle = tabs.tabText(tabIndex)
    globals.currentViewMode = tabTitle
    globals.get_field_image().update()
    