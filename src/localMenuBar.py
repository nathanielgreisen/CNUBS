from PySide6.QtWidgets import QMenuBar

# this might be the most fun part of the program
# This will be ideal setup for the menu bar, the stuff below may not be implemented yet,
# I'll add [Y] or [N] to signify if the feature is implemented or not and then a short comment explaining it

# CNUBS [N]
#   About CNUBS [N]
#   Changelog [N]
#   
# 
# File [Y]               // The file menu - for opening, saving, and creating new projects
#   New Project [N]      // Creates a new project, should ask if you want to save first
#   Open Project [N]     // Opens a project, should ask if you want to save first, I'll have to figure out file formatting for this
#   Save Project [N]     // Saves the current project, again I'll have to figure out file formatting for this
#   
#   
#
#

def initMenuBar(layout):
    menuBar = QMenuBar(layout.parentWidget())
    layout.setMenuBar(menuBar)
    fileTab = menuBar.addMenu("&File")
    editTab = menuBar.addMenu("&Edit")
    viewTab = menuBar.addMenu("&View")
    helpTab = menuBar.addMenu("&Help")
    fileTab.addAction("Test")
    editTab.addAction("Test")
    viewTab.addAction("Test")
    helpTab.addAction("Test")
