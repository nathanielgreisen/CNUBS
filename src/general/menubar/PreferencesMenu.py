from PySide6.QtWidgets import QDialog
from PySide6.QtCore import Qt

class PreferencesMenu:
    def __init__(self, parent):
        self.prefsMenu = QDialog(parent)
        self.prefsMenu.setWindowTitle("Preferences Menu")
        self.prefsMenu.resize(720, 480)
        self.prefsMenu.setMinimumSize(480, 320)
        self.prefsMenu.setMaximumSize(parent.width(), parent.height())
        self.prefsMenu.setWindowModality(Qt.WindowModality.WindowModal)
        
    def show(self):
            if self.prefsMenu.isMinimized():
                self.prefsMenu.showNormal()
            else:
                self.prefsMenu.show()
    
            self.prefsMenu.raise_()
            self.prefsMenu.activateWindow()