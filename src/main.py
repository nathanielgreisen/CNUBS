import sys
from PySide6.QtWidgets import QApplication, QWidget
from layoutManger import initLayout

# Main function, creates and runs the application
def main():
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle("CNUBS")
    window.resize(1280, 720) # default size, this might change
    
    initLayout(window) # create the page

    window.show()
    sys.exit(app.exec())

# allows running directly from this file
if __name__ == "__main__":
    main()