# this might be the most fun part of the program
# This will be ideal setup for the menu bar, the stuff below may not be implemented yet,
# I'll add [Y] or [N] to signify if the feature is FULLY implemented or not and then a short comment explaining it

# CNUBS [N]              // Main menu button 
#   About CNUBS [N]      // Shows a quick description of the program and the version information
#   Preferences [N]      // Preferences menu, idk why people dont call it settings but im a sheep so

# File [N]               // The file menu - for opening, saving, and creating new projects
#   New Project [N]      // Creates a new project, should ask if you want to save first
#   Open Project [N]     // Opens a project, should ask if you want to save first, I'll have to figure out file formatting for this
#   divider [Y]          // divider
#   Save Project [N]     // Saves the current project, again I'll have to figure out file formatting for this
#   Save Project As [N]  // Saves the current project as a new file, again I'll have to figure out file formatting for this
#   Open Recent [N]      // Opens a list of recent projects
#   divider [Y]          // divider
#   Exit [N]             // Exits program

# Edit [N]        // The edit menu
#   Undo [N]      // Undoes the last action
#   Redo [N]      // Redoes the last action

# View [N]                         // The view menu for changing layouts and stuff
#   Zoom In [N]                    // Zooms in on the map
#   Zoom Out [N]                   // Zooms out on the map
#   Fit to Window [N]              // Fits the map to the window size
#   divider [Y]                    // divider
#   Show/Hide Robot Footprint [N]  // Shows a square outline around the path at every point to show the robot's size, color changes if colliding with an object
#   Show/Hide Snapping Grid [Y]    // Shows a grid on the map with detail at the same level as the user's snapping grid
#   divider [Y]                    // divider because of forced Mac fullscreen button

# Trajectory [Y]            // The main menu for exporting trajectories
#   Export Trajectory [Y]   // Opens menu for exporting the trajectory, MOST IMPORTANT PART OF MENU BAR

# Help [Y]                // The help menu
#   Report an Issue [Y]   // Links to github issues page
#   Changelog [Y]        // Shows the changelog
#   License [Y]          // An actual license needs to be made first
#   Documentation [Y]    // Ill probably make this a github wiki page or something, idk yet
#   View GitHub [Y]      // Opens the github repo

from PySide6.QtWidgets import QMenuBar, QMessageBox
from PySide6.QtGui import QAction, QDesktopServices
from PySide6.QtCore import QUrl
from general.ExportTrajectoryMenu import ExportTrajectoryMenu
from general import globals
from motion import setActivePath

def initMenuBar(layout, field_image):
    menuBar = QMenuBar(layout.parentWidget())
    layout.setMenuBar(menuBar)
    window = layout.parentWidget()
    
    initFileMenu(menuBar)
    initEditMenu(menuBar)
    initViewMenu(menuBar, field_image)
    initTrajectoryMenu(menuBar, window)
    initHelpMenu(menuBar)

def initCNUBSMenu(menu):
    role = QAction.MenuRole

    menu.addAction("About CNUBS").setMenuRole(role.AboutRole)
    menu.addAction("Preferences…").setMenuRole(role.PreferencesRole)
    
def initFileMenu(menuBar):
    fileMenu = menuBar.addMenu("File")
    newProjectAction = fileMenu.addAction("New Project")
    openProjectAction = fileMenu.addAction("Open Project")
    fileMenu.addSeparator()  # divider
    saveProjectAction = fileMenu.addAction("Save Project")
    saveProjectAsAction = fileMenu.addAction("Save Project As")
    openRecentAction = fileMenu.addAction("Open Recent")

def initEditMenu(menuBar):
    editMenu = menuBar.addMenu("Edit")
    undoAction = editMenu.addAction("Undo")
    redoAction = editMenu.addAction("Redo")
    
def initViewMenu(menuBar, field_image):
    viewMenu = menuBar.addMenu("View")
    zoomInAction = viewMenu.addAction("Zoom In")
    zoomOutAction = viewMenu.addAction("Zoom Out")
    fitToWindowAction = viewMenu.addAction("Fit to Window")
    viewMenu.addSeparator()  # divider
    showHideRobotFootprintAction = viewMenu.addAction("Show/Hide Robot Footprint")
    createSnappingGrid(viewMenu, field_image) # creates the snapping grid menu item
    viewMenu.addSeparator()  # divider

def initTrajectoryMenu(menuBar, window):
    trajectoryMenu = menuBar.addMenu("Trajectory")
    exportTrajectoryAction = trajectoryMenu.addAction("Export Trajectory")
    activeMenu = None

    # this deletes any old menus if they existed before creating a new one
    def openExportMenu(checked=False):
        nonlocal activeMenu
        
        path = globals.active_path
        if path is None:
            QMessageBox.warning(
                window,
                "Export Trajectory", # title i think
                "Right now, export requires a path with only one Constant or Linear heading segment."
            )
            return
        
        if activeMenu is not None:
            activeMenu.exportMenu.close()
            activeMenu.exportMenu.deleteLater()
            activeMenu = None
        
        try:
            setActivePath(*path)
            activeMenu = createTrajectoryMenuWindow(window)
        except RuntimeError as e:
            QMessageBox.warning(
                window,
                "Export Trajectory",
                f"Couldnt prepare sample: {str(e)}"
            )
            return

    exportTrajectoryAction.triggered.connect(openExportMenu)
    
def initHelpMenu(menuBar):
    helpMenu = menuBar.addMenu("Help")
    initCNUBSMenu(helpMenu)
    createActionWithLink(helpMenu, "Report an Issue", "https://github.com/nathanielgreisen/CNUBS/issues")
    createActionWithLink(helpMenu, "Changelog", "https://github.com/nathanielgreisen/CNUBS/blob/prod/CHANGELOG.md")
    createActionWithLink(helpMenu, "License", "https://github.com/nathanielgreisen/CNUBS/blob/prod/LICENSE")
    createActionWithLink(helpMenu, "Documentation", "https://github.com/nathanielgreisen/CNUBS/blob/prod/README.md")
    createActionWithLink(helpMenu, "View GitHub", "https://github.com/nathanielgreisen/CNUBS")
    
def createSnappingGrid(viewMenu, field_image):
    showHideSnappingGridAction = viewMenu.addAction("Visualize Snapping Grid")
    showHideSnappingGridAction.setCheckable(True)
    showHideSnappingGridAction.toggled.connect(field_image.setSnappingGridVisible)

def createTrajectoryMenuWindow(window):
    exportMenu = ExportTrajectoryMenu(window)
    if exportMenu is None: return None
    exportMenu.setupLayout()
    exportMenu.show()
    return exportMenu

# Creates the button and coonects it to a url
def createActionWithLink(menuSection, name, url):
    action = menuSection.addAction(name)
    action.triggered.connect(lambda: QDesktopServices.openUrl(QUrl(url)))
    return action
