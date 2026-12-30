from PySide6.QtWidgets import QFormLayout, QGroupBox, QHBoxLayout, QLineEdit, QScrollArea, QSizePolicy, QWidget, QVBoxLayout, QLabel, QPushButton, QDoubleSpinBox, QToolButton, QGridLayout
from PySide6.QtCore import Qt
import general.globals as globals

class FlaggingTab(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.scrollLayout = None
        self.openMarker = None
        self.createLayout()
        self.refresh()

    # deletes all markers and flags and re renders them based on globals.flags
    def refresh(self):
        # Clear existing layout
        layout = self.scrollLayout
        if layout is None:
            return
        self.openMarker = None
        
        while layout.count() > 1:  # Keep the stretch  at the end
            item = layout.takeAt(0)
            if item is None:
                break
            
            # delete the 
            widget = item.widget()
            if widget is not None:
                widget.setParent(None)
                widget.deleteLater()
        
        # recreate  markers based on the current flags
        for uDict in sorted(globals.flags):
            self.displayMarker(uDict)
        globals.get_field_image().updateFlaggedUValues(list(globals.flags))

    # removes a marker and all of its flags and then refreshes
    def removeMarker(self, uDict):
        if not globals.flags.get(uDict): # look to see if it already exists
            return # if it doesn't exist, do nothing because theres nothing to display

        del globals.flags[uDict] # delete the marker and all of its flags
        self.refresh() # refresh the display to reflect the changes
    
    def createFlag(self, uDict, type, addFlagButton):
        flagLabel = self.findChild(QLabel, f"flagLabel_{uDict}")
        flagSettingsLayout = self.findChild(QFormLayout, f"flagSettingsLayout_{uDict}")
        addFlagButton.setChecked(False)
        
        if flagLabel and flagSettingsLayout: # do they exist
            if type == "function":
                currentID = max((flag["id"] for flag in globals.flags[uDict]["functions"]), default=0) + 1
                globals.flags[uDict]["functions"].append({"id": currentID, "function": f"function{currentID}", "args": {}}) # examples
                
                currentNum = int(flagLabel.text().split()[0])
                flagLabel.setText(f"{currentNum + 1} Flag(s)")
            elif type == "heading":
                if globals.flags[uDict]["heading"] is None:
                    currentNum = int(flagLabel.text().split()[0])
                    flagLabel.setText(f"{currentNum + 1} Flag(s)")
                globals.flags[uDict]["heading"] = {"mode": "constant", "angle_deg": 0.0} # these are examples
                
        self.displayFlags(uDict)
        
    def createFlagBox(self, uDict):
        flagBox = QGroupBox()
        flagBox.setVisible(False)
        flagSettingsLayout = QFormLayout()
        flagBox.setLayout(flagSettingsLayout)
        flagSettingsLayout.setObjectName(f"flagSettingsLayout_{uDict}")
        flagSettingsLayout.setContentsMargins(8,8,8,8)
        flagSettingsLayout.setVerticalSpacing(5)
        
        addFlagButton = QPushButton("Add Flag")
        flagSettingsLayout.addRow(addFlagButton)
        addFlagButton.setCheckable(True)
        
        createFlagButtonBox = QGroupBox()
        createFlagButtonBoxLayout = QVBoxLayout()
        createFlagButtonBox.setLayout(createFlagButtonBoxLayout)
        
        # these variable names are cooked but i literally dont know what else to put
        # create creating flag buttons
        createFunctionFlagButton = QPushButton("V5 Function")
        createHeadingFlagButton = QPushButton("Heading")
        createFlagButtonBoxLayout.addWidget(createFunctionFlagButton) # 5 words is crazy
        createFlagButtonBoxLayout.addWidget(createHeadingFlagButton)
        
        # hide the buttons until they dont want to do that anymore or something
        createFlagButtonBox.setVisible(False)
        addFlagButton.toggled.connect(createFlagButtonBox.setVisible)
        createFunctionFlagButton.clicked.connect(lambda: self.createFlag(uDict, "function", addFlagButton))
        createHeadingFlagButton.clicked.connect(lambda: self.createFlag(uDict, "heading", addFlagButton))
        
        
        flagSettingsLayout.addRow(createFlagButtonBox)        
        return flagBox
        
    def displayFlags(self, uDict):
        if not globals.flags.get(uDict): # look to see if it already exists
            return # if it doesn't exist, do nothing because theres nothing to display
        
        flagSettingsLayout = self.findChild(QFormLayout, f"flagSettingsLayout_{uDict}")
        if not flagSettingsLayout:
            return
        
        while flagSettingsLayout.rowCount() > 2:  # Keep the add flag button and create flag button box
            flagSettingsLayout.removeRow(0)
        
        # Display the function flags for this uDict
        for flag in globals.flags[uDict]["functions"]:
            flagWidget = self.createFlagSettingsWidget(uDict, flag, False)
            flagSettingsLayout.insertRow(flagSettingsLayout.rowCount() - 2, flagWidget)
            
        # display heading flag
        if globals.flags[uDict]["heading"] is not None:
            flagWidget = self.createFlagSettingsWidget(uDict, globals.flags[uDict]["heading"], True)
            flagSettingsLayout.insertRow(flagSettingsLayout.rowCount() - 2, flagWidget)

    def removeFlag(self, uDict, flag, heading, flagWidget):
        marker = globals.flags[uDict]
        if heading:
            marker["heading"] = None
        else:
            marker["functions"].remove(flag)

        flagCount = len(marker["functions"]) + int(marker["heading"] is not None)
        flagLabel = self.findChild(QLabel, f"flagLabel_{uDict}")
        flagLabel.setText(f"{flagCount} Flag(s)") if flagLabel else None
        flagSettingsLayout = self.findChild(QFormLayout, f"flagSettingsLayout_{uDict}")
        flagSettingsLayout.takeRow(flagWidget) if flagSettingsLayout else None
        flagWidget.hide()
        flagWidget.deleteLater()

    def createFlagSettingsWidget(self, uDict, flag, heading=False):
        # create the entire flag settings widget
        flagSettingsWidget = QWidget()
        flagSettingsLayout = QVBoxLayout(flagSettingsWidget)
        flagSettingsLayout.setContentsMargins(0, 0, 0, 0)
        flagSettingsLayout.setSpacing(2)
        
        # create the main flag button
        mainFlagButton = QToolButton()
        mainFlagButtonLayout = QVBoxLayout(mainFlagButton)
        mainFlagButton.setCheckable(True)
        mainFlagButton.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        mainFlagButtonLayout.setContentsMargins(10, 6, 10, 6)
        mainFlagButtonLayout.setSpacing(2)
        
        # create message box for flag settings
        flagSettingsMessageBox = QWidget()
        flagSettingsMessageBox.setVisible(False)
        settings = QGridLayout(flagSettingsMessageBox)
        
        settings.setContentsMargins(10, 8, 10, 8)
        settings.setHorizontalSpacing(8)
        settings.setVerticalSpacing(5)
        settings.setColumnStretch(1, 1) # add gap
        settings.setColumnStretch(2, 2)

        if not heading:
            # flag information labels
            mainFlagButtonFunction = QLabel(f"<b>{flag.get('function')}</b>")
            mainFlagButtonLayout.addWidget(mainFlagButtonFunction)
            mainFlagButtonArgs = QLabel(self.formatArgs(flag))
            mainFlagButtonLayout.addWidget(mainFlagButtonArgs)
            mainFlagButton.setMinimumHeight(mainFlagButtonLayout.sizeHint().height()) # fix height
            
            # title and function
            settings.addWidget(QLabel("<b>V5 Function Settings</b>"), 0, 0, 1, 3)
            settings.addWidget(QLabel("Function"), 1, 0)
            functionInput = QLineEdit(flag.get("function") or "")
            functionInput.editingFinished.connect(lambda: flag.update({"function": functionInput.text()}))
            functionInput.editingFinished.connect(lambda: mainFlagButtonFunction.setText(f"<b>{flag.get('function')}</b>"))
            settings.addWidget(functionInput, 1, 2)

            # reserve space for the delete buttons before the first argument is added
            argumentHeight = functionInput.sizeHint().height()
            deleteButtonSpace = QWidget()
            deleteButtonSpace.setFixedWidth(argumentHeight)
            settings.addWidget(deleteButtonSpace, 1, 3)

            # create a row for each argument
            addArgumentButton = QPushButton("Add Argument")
            settings.addWidget(addArgumentButton, 2, 2)

            def addArgument(name="", value=""):
                row = settings.rowCount() - 1
                nameInput = QLineEdit(name)
                nameInput.setPlaceholderText("Name")
                valueInput = QLineEdit(str(value))
                valueInput.setPlaceholderText("Value")
                settings.addWidget(nameInput, row, 0, 1, 2)
                settings.addWidget(valueInput, row, 2)
                argumentDeleteButton = QToolButton()
                argumentDeleteButton.setText("X")
                argumentDeleteButton.setStyleSheet("QToolButton { color: #a6362e; }") # red text
                argumentDeleteButton.setFixedSize(argumentHeight, argumentHeight)
                argumentDeleteButton.setToolTip("Delete argument")
                argumentDeleteButton.setAccessibleName("Delete argument")
                settings.addWidget(argumentDeleteButton, row, 3)
                settings.addWidget(addArgumentButton, row + 1, 2)

                def removeArgument():
                    flag["args"].pop(name, None)
                    mainFlagButtonArgs.setText(self.formatArgs(flag))
                    for widget in (nameInput, valueInput, argumentDeleteButton):
                        settings.removeWidget(widget)
                        widget.hide()
                        widget.deleteLater()

                argumentDeleteButton.clicked.connect(removeArgument)

                def updateArgument():
                    nonlocal name, value
                    newName = nameInput.text().strip()
                    args = flag["args"]
                    if not newName or (newName != name and newName in args):
                        nameInput.setText(name)
                        return

                    if valueInput.text() != str(value):
                        value = self.convertArgument(valueInput.text())
                    if name != newName:
                        args.pop(name, None)
                        name = newName
                    args[name] = value
                    mainFlagButtonArgs.setText(self.formatArgs(flag))

                nameInput.editingFinished.connect(updateArgument)
                valueInput.editingFinished.connect(updateArgument)

            for name, value in flag["args"].items():
                addArgument(name, value)
            addArgumentButton.clicked.connect(lambda: addArgument())

        # connection
        mainFlagButton.toggled.connect(flagSettingsMessageBox.setVisible)
        
        flagDeleteButton = QToolButton()
        flagDeleteButton.setText("X")
        flagDeleteButton.setFixedHeight(max(mainFlagButton.minimumHeight(), mainFlagButton.sizeHint().height()))
        flagDeleteButton.setStyleSheet("QToolButton { color: #a6362e; }") # red text
        flagDeleteButton.setToolTip("Delete flag")
        flagDeleteButton.setAccessibleName("Delete flag")
        flagDeleteButton.clicked.connect(lambda: self.removeFlag(uDict, flag, heading, flagSettingsWidget))

        # add button and box to main layout
        flagRow = QHBoxLayout()
        flagRow.setSpacing(3)
        flagRow.addWidget(mainFlagButton, 1)
        flagRow.addWidget(flagDeleteButton)
        flagSettingsLayout.addLayout(flagRow)
        flagSettingsLayout.addWidget(flagSettingsMessageBox)
        return flagSettingsWidget

    def formatArgs(self, flag):
        return ", ".join(f"{name}: {value}" for name, value in flag["args"].items())

    def convertArgument(self, text):
        if text.lower() in ("true", "false"):
            return text.lower() == "true"

        try:
            return int(text)
        except ValueError:
            try:
                return float(text)
            except ValueError:
                return text

    def displayMarker(self, uDict):
        if not globals.flags.get(uDict): # look to see if it already exists
            return # if it doesn't exist, do nothing because theres nothing to display
        # create a row for the marker and the delete button
        markerRowWidget = QWidget()
        markerRow = QHBoxLayout(markerRowWidget)
        markerRow.setContentsMargins(0, 0, 0, 0)
        markerRow.setSpacing(3)
        
        # create the marker button
        marker = QToolButton()
        marker.setObjectName(f"marker_{uDict}")
        marker.setCheckable(True)
        marker.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        markerLayout = QHBoxLayout()
        marker.setLayout(markerLayout)
        
        # The label for the marker, showing u value and number of flags
        uLabel = QLabel(f"u = {uDict/100:.2f}")
        uLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        
        # Calculate num of flags for  marker
        flagCount = len(globals.flags[uDict]["functions"]) + int(globals.flags[uDict]["heading"] is not None)
        flagLabel = QLabel(f"{flagCount} Flag(s)")
        flagLabel.setObjectName(f"flagLabel_{uDict}")
        flagLabel.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        markerLayout.addWidget(uLabel)
        markerLayout.addStretch()
        markerLayout.addWidget(flagLabel)
        
        # Give both buttons the same height while keeping the marker labels padded.
        markerLayout.setContentsMargins(10, 6, 10, 6)
        markerHeight = max(marker.sizeHint().height(), markerLayout.sizeHint().height())
        marker.setFixedHeight(markerHeight)

        markerDeleteButton = QToolButton()
        markerDeleteButton.setText("X")
        markerDeleteButton.setStyleSheet("QToolButton { color: #a6362e; }") # red text
        markerDeleteButton.setFixedSize(markerHeight, markerHeight)
        markerDeleteButton.setToolTip("Delete marker")
        markerDeleteButton.setAccessibleName(f"Delete marker at {uLabel.text()}")
        markerDeleteButton.clicked.connect(lambda: self.removeMarker(uDict))
        
        # create the flag box for the marker
        flag = self.createFlagBox(uDict)
        marker.toggled.connect(flag.setVisible)
        marker.toggled.connect(lambda checked: self.checkMarkers(marker, checked))
        
        markerRow.addWidget(marker, 1)
        markerRow.addWidget(markerDeleteButton)

        if self.scrollLayout is not None: # subtract 1 because keep stretch at the end yuhhhh
            self.scrollLayout.insertWidget(self.scrollLayout.count() - 1, markerRowWidget)
            self.scrollLayout.insertWidget(self.scrollLayout.count() - 1, flag)
            
        self.displayFlags(uDict) # Display flags for this marker
    
    # checks the currently checked markers to ensure that only one is checked at a time, and unchecks all others
    def checkMarkers(self, marker, checked):
        if checked:
            previous = self.openMarker
            self.openMarker = marker
            
            # uncheck the previous marker if it exists and is not the same as the current one
            if previous is not None and previous is not marker:
                previous.setChecked(False)
                
        elif self.openMarker is marker: # no markers are open anymore
            self.openMarker = None
    
    # create a new marker with flags
    def createNewMarker(self, u_value):
        uDict = round(u_value*100)
        if globals.flags.get(uDict): # look to see if it already exists
            return
        
        # createMarker main implementation
        globals.flags[uDict] = { # create the new flag and add it
            "heading": None,
            "functions": []
        }
        
        # display the new marker and reorder it correctly
        self.refresh() 
        
    # creates the main overall layout
    def createLayout(self):
        layout = QVBoxLayout() # create main layout
        layout.addWidget(QLabel("<h3>Not finalized yet!</h3>\n<h4>There is no real functionality to this page,</h4>\n<h4>use pathing page instead.</h4>"))
        
        # Flag button and input
        flagButtonBox = QHBoxLayout() # horiz layout
        addFlagButton = QPushButton("Add Marker at u =") # flag button
        flagButtonBox.addWidget(addFlagButton) # add flag button to horiz layout
        flagInput = QDoubleSpinBox() # flag input
        flagInput.setRange(0.0, 1.0) # set range
        flagInput.setValue(0.50) # set default value
        flagInput.setDecimals(2) # set number of decimal places
        flagInput.setSingleStep(0.01) # set single step
        flagButtonBox.addWidget(flagInput) # add flag input to horiz layout
        layout.addLayout(flagButtonBox) # add horiz layout to main layout
        addFlagButton.clicked.connect(lambda: self.createNewMarker(flagInput.value()))
        
        # Set up scroll area
        scrollArea = QScrollArea()
        scrollWidget = QWidget()
        self.scrollLayout = QVBoxLayout()
        scrollArea.setWidgetResizable(True)
        scrollArea.setWidget(scrollWidget)
        scrollWidget.setLayout(self.scrollLayout)
        self.scrollLayout.addStretch()
        
        layout.addWidget(scrollArea)
        
        self.setLayout(layout)
