from PySide6.QtWidgets import QDialog, QGridLayout, QLabel, QLineEdit, QSpinBox, QComboBox, QPushButton, QGroupBox, QHBoxLayout, QTextEdit, QToolButton
from PySide6.QtCore import Qt
import textwrap

class ExportTrajectoryMenu:
    def __init__(self, parent):
        self.exportMenu = QDialog(parent)
        self.exportMenu.setWindowTitle("Export Trajectory")
        self.exportMenu.resize(720, 480)
        self.exportMenu.setMinimumSize(480, 320)
        self.exportMenu.setMaximumSize(parent.width(), parent.height())
        self.exportMenu.setWindowModality(Qt.WindowModality.WindowModal)
        
    def setupLayout(self):
        layout = QGridLayout()
        self.exportMenu.setLayout(layout)

        trajectoryName = QLabel("Trajectory Name")
        trajectoryNameHelp = self.createHelpButton("trajectoryName")
        trajectoryVersionHelp = self.createHelpButton("trajectoryVersion")
        trajectoryVersion = QLabel("Trajectory Version")
        nameRow = QHBoxLayout()
        nameRow.setSpacing(6)
        nameRow.addWidget(trajectoryName)
        nameRow.addWidget(trajectoryNameHelp)
        nameRow.addStretch()
        layout.addLayout(nameRow, 0, 0)

        versionRow = QHBoxLayout()
        versionRow.setSpacing(6)
        versionRow.addWidget(trajectoryVersion)
        versionRow.addWidget(trajectoryVersionHelp)
        versionRow.addStretch()
        layout.addLayout(versionRow, 0, 1)
        
        trajectoryNameInput = QLineEdit()
        trajectoryVersionInput = QSpinBox()
        trajectoryVersionInput.setRange(1, 1000)
        trajectoryVersionInput.setPrefix("v")
        layout.addWidget(trajectoryNameInput, 1, 0)
        layout.addWidget(trajectoryVersionInput, 1, 1)
        
        sampleLabel = QLabel("Sample Label")
        exportFormatLabel = QLabel("Export Format")
        sampleInput = QSpinBox()
        sampleInput.setRange(0, 10000)
        sampleInput.setValue(1000)
        exportFormatInput = QComboBox()
        exportFormatInput.addItems(["Format 1", "Format 2", "Format 3"])
        
        sampleLabelHelp = self.createHelpButton("sampleLabel")
        exportFormatLabelHelp = self.createHelpButton("exportFormatLabel")
        sampleRow = QHBoxLayout()
        sampleRow.setSpacing(6)
        sampleRow.addWidget(sampleLabel)
        sampleRow.addWidget(sampleLabelHelp)
        sampleRow.addStretch()
        layout.addLayout(sampleRow, 2, 0)

        exportFormatRow = QHBoxLayout()
        exportFormatRow.setSpacing(6)
        exportFormatRow.addWidget(exportFormatLabel)
        exportFormatRow.addWidget(exportFormatLabelHelp)
        exportFormatRow.addStretch()
        layout.addLayout(exportFormatRow, 2, 1)

        versionRow = QHBoxLayout()
        versionRow.setSpacing(6)
        versionRow.addWidget(trajectoryVersion)
        versionRow.addWidget(trajectoryVersionHelp)
        versionRow.addStretch()
        layout.addLayout(versionRow, 0, 1)
        
        layout.addWidget(sampleInput, 3, 0)
        layout.addWidget(exportFormatInput, 3, 1)
        
        
        layout.setRowStretch(4, 1)
        
        resultBox = QGroupBox("Result")
        resultText = QTextEdit("Loading export result..")
        resultText.setReadOnly(True)
        for i in range(70):
            resultText.setText(resultText.toPlainText() + "\n " + str(i))
        resultLayout = QHBoxLayout()
        resultLayout.addWidget(resultText, 0)
        resultBox.setLayout(resultLayout)
        layout.addWidget(resultBox, 4, 0, 1, 2)
        
        buttonsLayout = QHBoxLayout()
        cancelButton = QPushButton("Cancel")
        exportButton = QPushButton("Export")
        buttonsLayout.addStretch()
        buttonsLayout.addWidget(exportButton)
        buttonsLayout.addWidget(cancelButton)
        layout.addLayout(buttonsLayout, 5, 1)
        cancelButton.clicked.connect(self.exportMenu.close)

    def createHelpButton(self, type):
        finalButton = QToolButton()
        finalButton.setText("?")
        finalButton.setFixedSize(20, 20)
        finalButton.setObjectName("trajectoryHelpButton") # this allows styles to be added
        match type:
            case "trajectoryName":
                finalButton.setAccessibleName("About Trajectory Name")
                finalButton.setToolTip("""
                    This is the name of the trajectory to be exported. It should be
                    a unique name that accurately describes the trajectory. For example,
                    if the trajectory is a path where robot 1 named "Turbo" is on red side attempting
                    the team's strategy #1, the name could be "TurboRed_Strategy1". This way,
                    people can easily identify the purpose of the trajectory.
                """)
            case "trajectoryVersion":
                finalButton.setAccessibleName("About Trajectory Version")
                finalButton.setToolTip("""
                    This is the version of the trajectory. Every time a trajectory is exported,
                    the version should be incremented by 1. This way, people can easily identify
                    which version of the trajectory they are using.
                """)
            case "sampleLabel":
                finalButton.setAccessibleName("About Sample Label")
                finalButton.setToolTip("""
                    This is the number of samples to be taken from the trajectory. The more samples,
                    the more accurate the trajectory will be, but it will also be a higher file size.
                    The default time resolution is 1 sample every 10 milliseconds, so for a 30 second
                    autonomous, the number of samples would be 3001 (including the first sample at t=0).
                    For a 60 second autonomous, the number of samples would be 6001.
                """)
            case "exportFormat":
                finalButton.setAccessibleName("About Export Format")
                finalButton.setToolTip("""
                    This is the format in which the trajectory will be exported. I will get back to updating
                    this in the future, so if someone reads this, please let me know because that means I
                    did not update it when the export formats were actually implemented.
                """)
        finalButton.setToolTip(textwrap.dedent(finalButton.toolTip()).strip())
        return finalButton
                

    def show(self):
        if self.exportMenu.isMinimized():
            self.exportMenu.showNormal()
        else:
            self.exportMenu.show()

        self.exportMenu.raise_()
        self.exportMenu.activateWindow()