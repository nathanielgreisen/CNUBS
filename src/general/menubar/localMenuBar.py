from PySide6.QtWidgets import QDialog, QHBoxLayout, QMenuBar, QMessageBox, QPushButton, QVBoxLayout, QLabel, QWidget
from PySide6.QtGui import QAction, QDesktopServices
from PySide6.QtCore import QUrl, Qt
from general.menubar.ExportTrajectoryMenu import ExportTrajectoryMenu
from general.menubar.PreferencesMenu import PreferencesMenu
from general.resourcePaths import get_version
from general import globals
from motion import setActivePath

def initMenuBar(layout):
    menuBar = QMenuBar(layout.parentWidget())
    layout.setMenuBar(menuBar)
    window = layout.parentWidget()
    
    initFileMenu(menuBar)
    initEditMenu(menuBar)
    initViewMenu(menuBar)
    initTrajectoryMenu(menuBar, window)
    initHelpMenu(menuBar, window)

def initCNUBSMenu(menu, window):
    role = QAction.MenuRole

    about_action = menu.addAction("About CNUBS")
    about_action.setMenuRole(role.AboutRole)
    about_action.triggered.connect(lambda: createAboutMenu(window))

    prefs_action = menu.addAction("Preferences…")
    prefs_action.setMenuRole(role.PreferencesRole)
    prefs_action.triggered.connect(lambda: createPreferencesMenu(window))
    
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
    
def initViewMenu(menuBar):
    viewMenu = menuBar.addMenu("View")
    zoomInAction = viewMenu.addAction("Zoom In")
    zoomOutAction = viewMenu.addAction("Zoom Out")
    fitToWindowAction = viewMenu.addAction("Fit to Window")
    viewMenu.addSeparator()  # divider
    showHideRobotFootprintAction = viewMenu.addAction("Show/Hide Robot Footprint")
    createSnappingGrid(viewMenu) # creates the snapping grid menu item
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
                f"Couldn't prepare sample: {str(e)}"
            )
            return

    exportTrajectoryAction.triggered.connect(openExportMenu)
    
def initHelpMenu(menuBar, window):
    helpMenu = menuBar.addMenu("Help")
    initCNUBSMenu(helpMenu, window)
    createActionWithLink(helpMenu, "Report an Issue", "https://github.com/nathanielgreisen/CNUBS/issues")
    createActionWithLink(helpMenu, "Changelog", "https://github.com/nathanielgreisen/CNUBS/blob/prod/CHANGELOG.md")
    createActionWithLink(helpMenu, "License", "https://github.com/nathanielgreisen/CNUBS/blob/prod/LICENSE")
    createActionWithLink(helpMenu, "Documentation", "https://github.com/nathanielgreisen/CNUBS/blob/prod/README.md")
    createActionWithLink(helpMenu, "View GitHub", "https://github.com/nathanielgreisen/CNUBS")


### HELPER FUNCTIONS ###
# i was inspired by the macos about menu
def createAboutMenu(window):
    aboutMenu = QDialog(window)
    aboutMenu.setWindowTitle("About CNUBS")
    aboutMenu.setFixedSize(340, 490)

    layout = QVBoxLayout(aboutMenu)
    layout.setContentsMargins(24, 32, 24, 24)
    layout.setSpacing(6)

    # logo
    logo = QLabel()
    logo.setPixmap(window.windowIcon().pixmap(160, 160))
    logo.setAlignment(Qt.AlignmentFlag.AlignCenter)

    # app name and version
    title = QLabel("CNUBS")
    title.setAlignment(Qt.AlignmentFlag.AlignCenter)
    title.setStyleSheet("font-size: 26px; font-weight: bold;")
    version = QLabel(f"Version {get_version()}")
    version.setAlignment(Qt.AlignmentFlag.AlignCenter)
    version.setStyleSheet("font-size: 14px; color: gray;")

    # desc
    description = QLabel("CNUBS is an advanced robotics path planning, simulating, and generation tool to improve autonomous motion for Vex Robotics.")
    description.setAlignment(Qt.AlignmentFlag.AlignCenter)
    description.setWordWrap(True)
    
    # open github button
    buttonWidget = QWidget()
    buttonRow = QHBoxLayout(buttonWidget)
    githubButton = QPushButton("GitHub")
    githubButton.clicked.connect(lambda: QDesktopServices.openUrl(QUrl("https://github.com/nathanielgreisen/CNUBS")))
    changelogButton = QPushButton("Changelog")
    changelogButton.clicked.connect(lambda: QDesktopServices.openUrl(QUrl("https://github.com/nathanielgreisen/CNUBS/blob/prod/CHANGELOG.md")))
    licenseButton = QPushButton("License")
    licenseButton.clicked.connect(lambda: QDesktopServices.openUrl(QUrl("https://github.com/nathanielgreisen/CNUBS/blob/prod/LICENSE")))
    for button in (githubButton, changelogButton, licenseButton):
        button.setAutoDefault(False)
        button.setDefault(False)
        buttonRow.addWidget(button)
    
    copyrightLabel = QLabel("© 2026 Nathaniel Greisen, Hannah Rehard")
    copyrightLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
    copyrightLabel.setStyleSheet("font-size: 11px; color: gray;")

    # layout stuff
    layout.addStretch()
    layout.addWidget(logo)
    layout.addSpacing(20)
    layout.addWidget(title)
    layout.addWidget(version)
    layout.addSpacing(24)
    layout.addWidget(description)
    layout.addSpacing(10)
    layout.addWidget(buttonWidget, alignment=Qt.AlignmentFlag.AlignCenter)
    layout.addSpacing(5)
    layout.addWidget(copyrightLabel)
    layout.addStretch()

    aboutMenu.exec() # runn
    aboutMenu.deleteLater()

def createPreferencesMenu(window):
    prefsMenu = PreferencesMenu(window)
    if prefsMenu is None: return None
    # prefsMenu.setupLayout()
    prefsMenu.show()
    return prefsMenu

def createSnappingGrid(viewMenu):
    showHideSnappingGridAction = viewMenu.addAction("Visualize Snapping Grid")
    showHideSnappingGridAction.setCheckable(True)
    showHideSnappingGridAction.toggled.connect(globals.get_field_image().setSnappingGridVisible)

def createTrajectoryMenuWindow(window):
    exportMenu = ExportTrajectoryMenu(window)
    if exportMenu is None: return None
    exportMenu.setupLayout()
    exportMenu.show()
    return exportMenu

# Creates the button and connects it to a url
def createActionWithLink(menuSection, name, url):
    action = menuSection.addAction(name)
    action.triggered.connect(lambda: QDesktopServices.openUrl(QUrl(url)))
    return action