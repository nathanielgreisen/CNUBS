from PySide6.QtWidgets import QDialog, QFileDialog, QGridLayout, QLabel, QLineEdit, QSpinBox, QComboBox, QPushButton, QGroupBox, QHBoxLayout, QTextEdit, QToolButton
from PySide6.QtCore import Qt
from errno import EROFS
import textwrap, json
import struct
import psutil, sys, os
import general.globals as globals
from motion import prepareSamples, getSample

class ExportTrajectoryMenu:
    def __init__(self, parent):
        self.exportMenu = QDialog(parent)
        self.exportMenu.setWindowTitle("Export Trajectory")
        self.exportMenu.resize(720, 480)
        self.exportMenu.setMinimumSize(480, 320)
        self.exportMenu.setMaximumSize(parent.width(), parent.height())
        self.exportMenu.setWindowModality(Qt.WindowModality.WindowModal)
        self.resultText = None
        self.resultBox = None
        self.trajectoryVersionInput = None
        self.trajectoryNameInput = None
        self.exampleNumInput = None
        self.exportFormatInput = None
        self.progressLabel = None
        self.totalSamples = prepareSamples(globals.MS_PER_SAMPLE) # 10 milliseconds between sample
    
    # This section is filled with placeholders, but it will contain the actual
    # motion functions to get the 3 pieces of data needed per sample
    # This is what the actual sample will look like:
    # nominal_state   // This is what the robot's position and velocity should be at the sample, contains x, y, theta, v_x, v_y, omega (rotational velocity)
    # nominal_voltage // This is what the robot's voltage for all 8 motors should be at the sample, contains 8 values
    # feedback_gain   // This is an 8x6 gain matrix, 6 gain values for each motor.
    def getSample(self, index, showRounding):
        sample = getSample(index)
        if sample is not None:
            finalNominalState = sample.nominal_state
            finalNominalVoltage = sample.nominal_voltage
            finalFeedbackGain = sample.feedback_gain
            finalCorrectionCost = sample.correction_cost
            
            # fix last sample not having feedback gain and correction cost
            if index == self.totalSamples - 1 and finalFeedbackGain is None and finalCorrectionCost is None:
                finalFeedbackGain = [[0.0] * 6 for _ in range(8)]
                finalCorrectionCost = [[0.0] * 8 for _ in range(8)]
            
            # this will literally never happen but just to appease vscode
            if finalFeedbackGain is None or finalCorrectionCost is None:
                raise ValueError(f"Missing TVLQR matrices at sample {index}")

            if showRounding:
                finalNominalState = [round(num, 3) for num in finalNominalState]
                finalNominalVoltage = [round(num, 3) for num in finalNominalVoltage]
                finalFeedbackGain = [[round(num, 3) for num in row] for row in finalFeedbackGain]
                finalCorrectionCost = [[round(num, 3) for num in row] for row in finalCorrectionCost]

            return finalNominalState, finalNominalVoltage, finalFeedbackGain, finalCorrectionCost
        # uh oh
        # hopefully this is clear that something went wrong, idk what other numbers to put
        return [404, 404, 404, 404, 404, 404], [404, 404, 404, 404, 404, 404, 404, 404], [[404, 404, 404, 404, 404, 404] for _ in range(8)], [[404, 404, 404, 404, 404, 404, 404, 404] for _ in range(8)]

    def handleExport(self):
        if self.progressLabel is None:
            return
        if self.exportFormatInput is None or self.trajectoryNameInput is None or self.trajectoryVersionInput is None:
            self.progressLabel.setText("Error: One or more inputs are not initialized.")
            return
        
        # create the output
        file_path = ""
        self.progressLabel.setText("Exporting...")
        sd_card_export = self.exportFormatInput.currentText() == "Binary SD-Card (Recommended)"
        if sd_card_export:
            try:
                sd_card_path = self.find_sd_card_path()
            except OSError as e:
                self.progressLabel.setText(f"Error finding SD card: {e}")
                return
            if sd_card_path is None:
                self.progressLabel.setText("Error: No SD card found.")
                return
            file_path = os.path.join(sd_card_path, "trajectory.bin")
            
        # create the file dialog for the user to select where to save the file
        elif self.exportFormatInput.currentText() == "C++ Raw":
            file_path, selected_filter = QFileDialog.getSaveFileName(
                self.exportMenu,
                "Export Trajectory", 
                "trajectory.cpp",
                "C++ Files (*.cpp);;All Files (*)",
            )
        else: # JSON
            file_path, selected_filter = QFileDialog.getSaveFileName(
                self.exportMenu,
                "Export Trajectory", 
                "trajectory.json",
                "JSON Files (*.json);;All Files (*)",
            )
        
        if file_path:
            try:
                if sd_card_export:
                    record = struct.Struct("<126f") # 126 little-endian 32-bit floats
                    with open(file_path, "wb") as file:
                        file.write(struct.pack("<4sI", b"TRJ2", self.totalSamples))

                        for i in range(self.totalSamples):
                            state, voltage, gain, cost = self.getSample(i, False)
                            gains = [value for row in gain for value in row]
                            costs = [value for row in cost for value in row]
                            file.write(record.pack(*state, *voltage, *gains, *costs))
                else:
                    with open(file_path, "w", encoding="utf-8") as file:
                        file.write(self.formatData(
                            self.exportFormatInput.currentText(),
                            0,
                            self.totalSamples,
                            self.trajectoryNameInput.text(),
                            self.trajectoryVersionInput.value(),
                            False
                        ))
                self.progressLabel.setText(f"Exported to {file_path}")
                self.exportMenu.close()
            except OSError as e:
                if sd_card_export and (isinstance(e, PermissionError) or e.errno == EROFS):
                    self.progressLabel.setText(
                        f"Cannot write to {file_path}. Check the SD adapter's lock switch. "
                        "If the file already exists, close it or try a different trajectory name."
                    )
                else:
                    self.progressLabel.setText(f"Error exporting: {e}")
            except Exception as e:
                self.progressLabel.setText(f"Error exporting: {e}")
        else:
            self.progressLabel.setText("Export canceled. Click Export to try again.")
    
    def find_sd_card_path(self):
        read_only_path = None
        for partition in psutil.disk_partitions(all=False):
            options = partition.opts.lower().split(",")
            if sys.platform == "win32":
                if "removable" not in options or not partition.fstype:
                    continue
            elif sys.platform == "darwin":
                if not partition.mountpoint.startswith("/Volumes/") or partition.fstype.lower() != "msdos":
                    continue
            elif sys.platform.startswith("linux"):
                if not partition.device.startswith("/dev/") or not partition.mountpoint.startswith(("/media/", "/run/media/")):
                    continue
            else:
                continue

            if "rw" in options:
                return partition.mountpoint
            if "ro" in options and read_only_path is None:
                read_only_path = partition.mountpoint

        if read_only_path is not None:
            raise PermissionError(
                f"{read_only_path} is read-only. Check the SD adapter's lock switch."
            )
        return None
    
    def refreshResult(self):
        # ERROR CHECKING, none of this should ever happen but idk man people love to break stuff
        if self.resultText is None or self.resultBox is None:
            return
        if self.trajectoryNameInput is None:
            self.resultText.setText("Error: Trajectory name input is not initialized.")
            return
        if self.trajectoryVersionInput is None:
            self.resultText.setText("Error: Trajectory version input is not initialized.")
            return
        if self.exportFormatInput is None:
            self.resultText.setText("Error: Export format input is not initialized.")
            return
        if self.exampleNumInput is None:
            self.resultText.setText("Error: Example number input is not initialized.")
            return
        if not isinstance(self.totalSamples, int):
            self.resultText.setText(f"Error with TOPP-RA: {self.totalSamples}")
            return

        self.resultText.setText("Loading export result...")
        finalResult = self.formatData(self.exportFormatInput.currentText(), 0, min(self.exampleNumInput.value(),self.totalSamples), self.trajectoryNameInput.text(), self.trajectoryVersionInput.value(), True)
        self.resultText.setText(finalResult)
        self.resultBox.setTitle(f"Result Preview - only shows {min(self.exampleNumInput.value(), self.totalSamples)} samples")
        self.progressLabel.setText("Click Export to begin.") if self.progressLabel is not None else None

    # this function formats the data in binary just for the preview
    def formatBinaryPreview(self, index, end_index, showRounding):
        def bits(data): # helper yar
            return " ".join(f"{byte:08b}" for byte in data)
        
        # pack the header
        header = struct.pack("<4sI", b"TRJ2", self.totalSamples)
        lines = [
            f"{bits(header[:4])}   TRJ2",
            f"{bits(header[4:])}   sample count = {self.totalSamples}",
        ]
        
        for sample_index in range(index, end_index):
            state, voltage, gain, cost = self.getSample(sample_index, showRounding) # create fields 
            fields = [(f"state[{i}]", value) for i, value in enumerate(state)]
            fields += [(f"voltage[{i}]", value) for i, value in enumerate(voltage)]
            fields += [
                (f"gain[{row}][{col}]", value)
                for row, values in enumerate(gain)
                for col, value in enumerate(values)
            ]
            fields += [
                (f"cost[{row}][{col}]", value)
                for row, values in enumerate(cost)
                for col, value in enumerate(values)
            ]

            lines.append("")
            for label, value in fields:
                packed = struct.pack("<f", value) # pack the values
                lines.append( # and append line
                    f"{bits(packed)}   sample {sample_index}, {label} = {value}"
                )

        return "\n".join(lines)

    # returns the formatted data from [index,end_index)
    def formatData(self, format, index, end_index, trajectoryNameInput, trajectoryVersionInput, showRounding):
        importLine = "#include \"trajectory.h\""
        titleRow = ""
        trajectoryTitle = ""
        cappedSamples = end_index - index
        trailingComma = ","
        currentFormattedSample = [""] * cappedSamples
        
        if self.totalSamples == 0:
            return "Error: No samples to export"
        
        if format == "Binary SD-Card (Recommended)":
            return self.formatBinaryPreview(index, end_index, showRounding)
        
        for i in range(cappedSamples):
            if i >= end_index: # make sure we arent getting a sample that doesnt exist
                break
            
            nominal_state, nominal_voltage, feedback_gain, correction_cost = self.getSample(i+index, showRounding)
            
            # converts all values to float so they write as 0.0 instead of 0
            nominal_state = [float(value) for value in nominal_state]
            nominal_voltage = [float(value) for value in nominal_voltage]
            feedback_gain = [
                [float(value) for value in row]
                for row in feedback_gain
            ]
            correction_cost = [
                [float(value) for value in row]
                for row in correction_cost
            ]
            
            if format == "C++ Raw": # C++ format
                trailingComma = "," # possibly remove or add trailing comma depending on if this is the last sample or not
                if i == self.totalSamples - 1:
                    trailingComma = "\n};"
                
                titleRow = importLine + "\n\n" + f"// {trajectoryNameInput} - v{trajectoryVersionInput}\nconst int sampleCount = {self.totalSamples};"
                trajectoryTitle = "const TrajectorySample trajectory[] = {"
                
                currentFormattedSample[i] = (
                    f"    // S{i+index}\n"
                    f"    {{\n"
                    f"        {{{nominal_state[0]}f, {nominal_state[1]}f, {nominal_state[2]}f, {nominal_state[3]}f, {nominal_state[4]}f, {nominal_state[5]}f}},\n"
                    f"        {{{nominal_voltage[0]}f, {nominal_voltage[1]}f, {nominal_voltage[2]}f, {nominal_voltage[3]}f, {nominal_voltage[4]}f, {nominal_voltage[5]}f, {nominal_voltage[6]}f, {nominal_voltage[7]}f}},\n"
                    f"        {{\n"
                    f"            {{{feedback_gain[0][0]}f, {feedback_gain[0][1]}f, {feedback_gain[0][2]}f, {feedback_gain[0][3]}f, {feedback_gain[0][4]}f, {feedback_gain[0][5]}f}},\n"
                    f"            {{{feedback_gain[1][0]}f, {feedback_gain[1][1]}f, {feedback_gain[1][2]}f, {feedback_gain[1][3]}f, {feedback_gain[1][4]}f, {feedback_gain[1][5]}f}},\n"
                    f"            {{{feedback_gain[2][0]}f, {feedback_gain[2][1]}f, {feedback_gain[2][2]}f, {feedback_gain[2][3]}f, {feedback_gain[2][4]}f, {feedback_gain[2][5]}f}},\n"
                    f"            {{{feedback_gain[3][0]}f, {feedback_gain[3][1]}f, {feedback_gain[3][2]}f, {feedback_gain[3][3]}f, {feedback_gain[3][4]}f, {feedback_gain[3][5]}f}},\n"
                    f"            {{{feedback_gain[4][0]}f, {feedback_gain[4][1]}f, {feedback_gain[4][2]}f, {feedback_gain[4][3]}f, {feedback_gain[4][4]}f, {feedback_gain[4][5]}f}},\n"
                    f"            {{{feedback_gain[5][0]}f, {feedback_gain[5][1]}f, {feedback_gain[5][2]}f, {feedback_gain[5][3]}f, {feedback_gain[5][4]}f, {feedback_gain[5][5]}f}},\n"
                    f"            {{{feedback_gain[6][0]}f, {feedback_gain[6][1]}f, {feedback_gain[6][2]}f, {feedback_gain[6][3]}f, {feedback_gain[6][4]}f, {feedback_gain[6][5]}f}},\n"
                    f"            {{{feedback_gain[7][0]}f, {feedback_gain[7][1]}f, {feedback_gain[7][2]}f, {feedback_gain[7][3]}f, {feedback_gain[7][4]}f, {feedback_gain[7][5]}f}}\n"
                    f"        }},\n"
                    f"        {{\n"
                    f"            {{{correction_cost[0][0]}f, {correction_cost[0][1]}f, {correction_cost[0][2]}f, {correction_cost[0][3]}f, {correction_cost[0][4]}f, {correction_cost[0][5]}f, {correction_cost[0][6]}f, {correction_cost[0][7]}f}},\n"
                    f"            {{{correction_cost[1][0]}f, {correction_cost[1][1]}f, {correction_cost[1][2]}f, {correction_cost[1][3]}f, {correction_cost[1][4]}f, {correction_cost[1][5]}f, {correction_cost[1][6]}f, {correction_cost[1][7]}f}},\n"
                    f"            {{{correction_cost[2][0]}f, {correction_cost[2][1]}f, {correction_cost[2][2]}f, {correction_cost[2][3]}f, {correction_cost[2][4]}f, {correction_cost[2][5]}f, {correction_cost[2][6]}f, {correction_cost[2][7]}f}},\n"
                    f"            {{{correction_cost[3][0]}f, {correction_cost[3][1]}f, {correction_cost[3][2]}f, {correction_cost[3][3]}f, {correction_cost[3][4]}f, {correction_cost[3][5]}f, {correction_cost[3][6]}f, {correction_cost[3][7]}f}},\n"
                    f"            {{{correction_cost[4][0]}f, {correction_cost[4][1]}f, {correction_cost[4][2]}f, {correction_cost[4][3]}f, {correction_cost[4][4]}f, {correction_cost[4][5]}f, {correction_cost[4][6]}f, {correction_cost[4][7]}f}},\n"
                    f"            {{{correction_cost[5][0]}f, {correction_cost[5][1]}f, {correction_cost[5][2]}f, {correction_cost[5][3]}f, {correction_cost[5][4]}f, {correction_cost[5][5]}f, {correction_cost[5][6]}f, {correction_cost[5][7]}f}},\n"
                    f"            {{{correction_cost[6][0]}f, {correction_cost[6][1]}f, {correction_cost[6][2]}f, {correction_cost[6][3]}f, {correction_cost[6][4]}f, {correction_cost[6][5]}f, {correction_cost[6][6]}f, {correction_cost[6][7]}f}},\n"
                    f"            {{{correction_cost[7][0]}f, {correction_cost[7][1]}f, {correction_cost[7][2]}f, {correction_cost[7][3]}f, {correction_cost[7][4]}f, {correction_cost[7][5]}f, {correction_cost[7][6]}f, {correction_cost[7][7]}f}}\n" 
                    f"        }}\n"
                    f"    }}{trailingComma}\n"
                )
            else: # JSON
                trailingComma = "," # possibly remove or add trailing comma depending on if this is the last sample or not
                if i == self.totalSamples - 1:
                    trailingComma = "\n    ]\n}"
                titleRow = f"{{\n    \"trajectory_name\": {json.dumps(trajectoryNameInput)},\n    \"trajectory_version\": {trajectoryVersionInput},\n    \"num_samples\": {self.totalSamples},"
                trajectoryTitle = "    \"trajectory\": ["
                currentFormattedSample[i] = (
                    f"        {{\n"
                    f"            \"current_index\": {i+index},\n"
                    f"            \"nominal_state\": [{nominal_state[0]}, {nominal_state[1]}, {nominal_state[2]}, {nominal_state[3]}, {nominal_state[4]}, {nominal_state[5]}],\n"
                    f"            \"nominal_voltage\": [{nominal_voltage[0]}, {nominal_voltage[1]}, {nominal_voltage[2]}, {nominal_voltage[3]}, {nominal_voltage[4]}, {nominal_voltage[5]}, {nominal_voltage[6]}, {nominal_voltage[7]}],\n"
                    f"            \"feedback_gain\": [\n"
                    f"                [{feedback_gain[0][0]}, {feedback_gain[0][1]}, {feedback_gain[0][2]}, {feedback_gain[0][3]}, {feedback_gain[0][4]}, {feedback_gain[0][5]}],\n"
                    f"                [{feedback_gain[1][0]}, {feedback_gain[1][1]}, {feedback_gain[1][2]}, {feedback_gain[1][3]}, {feedback_gain[1][4]}, {feedback_gain[1][5]}],\n"
                    f"                [{feedback_gain[2][0]}, {feedback_gain[2][1]}, {feedback_gain[2][2]}, {feedback_gain[2][3]}, {feedback_gain[2][4]}, {feedback_gain[2][5]}],\n"
                    f"                [{feedback_gain[3][0]}, {feedback_gain[3][1]}, {feedback_gain[3][2]}, {feedback_gain[3][3]}, {feedback_gain[3][4]}, {feedback_gain[3][5]}],\n"
                    f"                [{feedback_gain[4][0]}, {feedback_gain[4][1]}, {feedback_gain[4][2]}, {feedback_gain[4][3]}, {feedback_gain[4][4]}, {feedback_gain[4][5]}],\n"
                    f"                [{feedback_gain[5][0]}, {feedback_gain[5][1]}, {feedback_gain[5][2]}, {feedback_gain[5][3]}, {feedback_gain[5][4]}, {feedback_gain[5][5]}],\n"
                    f"                [{feedback_gain[6][0]}, {feedback_gain[6][1]}, {feedback_gain[6][2]}, {feedback_gain[6][3]}, {feedback_gain[6][4]}, {feedback_gain[6][5]}],\n"
                    f"                [{feedback_gain[7][0]}, {feedback_gain[7][1]}, {feedback_gain[7][2]}, {feedback_gain[7][3]}, {feedback_gain[7][4]}, {feedback_gain[7][5]}]\n"
                    f"            ],\n"
                    f"            \"correction_cost\": [\n"
                    f"                [{correction_cost[0][0]}, {correction_cost[0][1]}, {correction_cost[0][2]}, {correction_cost[0][3]}, {correction_cost[0][4]}, {correction_cost[0][5]}, {correction_cost[0][6]}, {correction_cost[0][7]}],\n"
                    f"                [{correction_cost[1][0]}, {correction_cost[1][1]}, {correction_cost[1][2]}, {correction_cost[1][3]}, {correction_cost[1][4]}, {correction_cost[1][5]}, {correction_cost[1][6]}, {correction_cost[1][7]}],\n"
                    f"                [{correction_cost[2][0]}, {correction_cost[2][1]}, {correction_cost[2][2]}, {correction_cost[2][3]}, {correction_cost[2][4]}, {correction_cost[2][5]}, {correction_cost[2][6]}, {correction_cost[2][7]}],\n"
                    f"                [{correction_cost[3][0]}, {correction_cost[3][1]}, {correction_cost[3][2]}, {correction_cost[3][3]}, {correction_cost[3][4]}, {correction_cost[3][5]}, {correction_cost[3][6]}, {correction_cost[3][7]}],\n"
                    f"                [{correction_cost[4][0]}, {correction_cost[4][1]}, {correction_cost[4][2]}, {correction_cost[4][3]}, {correction_cost[4][4]}, {correction_cost[4][5]}, {correction_cost[4][6]}, {correction_cost[4][7]}],\n"
                    f"                [{correction_cost[5][0]}, {correction_cost[5][1]}, {correction_cost[5][2]}, {correction_cost[5][3]}, {correction_cost[5][4]}, {correction_cost[5][5]}, {correction_cost[5][6]}, {correction_cost[5][7]}],\n"
                    f"                [{correction_cost[6][0]}, {correction_cost[6][1]}, {correction_cost[6][2]}, {correction_cost[6][3]}, {correction_cost[6][4]}, {correction_cost[6][5]}, {correction_cost[6][6]}, {correction_cost[6][7]}],\n"
                    f"                [{correction_cost[7][0]}, {correction_cost[7][1]}, {correction_cost[7][2]}, {correction_cost[7][3]}, {correction_cost[7][4]}, {correction_cost[7][5]}, {correction_cost[7][6]}, {correction_cost[7][7]}]\n"
                    f"            ]\n"
                    f"        }}{trailingComma}\n"
                )
        
        
        finalResult = titleRow + "\n" + trajectoryTitle + "\n" + "".join(currentFormattedSample) 
        return finalResult
        

    # This function is really long and hard to read, but I'm going to leave it like this
    # for now because decomposition is not really worth my time sorry lol but i added comments
    def setupLayout(self):
        # create layout
        layout = QGridLayout()
        self.exportMenu.setLayout(layout)

        # create labels and inputs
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

        # create version row
        versionRow = QHBoxLayout()
        versionRow.setSpacing(6)
        versionRow.addWidget(trajectoryVersion)
        versionRow.addWidget(trajectoryVersionHelp)
        versionRow.addStretch()
        layout.addLayout(versionRow, 0, 1)
        
        # create inputs
        self.trajectoryNameInput = QLineEdit()
        self.trajectoryNameInput.setText("New Trajectory")
        self.trajectoryVersionInput = QSpinBox()
        self.trajectoryVersionInput.setRange(1, 1000)
        self.trajectoryVersionInput.setPrefix("v")
        layout.addWidget(self.trajectoryNameInput, 1, 0)
        layout.addWidget(self.trajectoryVersionInput, 1, 1)
        
        # create sample and export format rows
        exampleNumLabel = QLabel("Example Samples Count")
        exportFormatLabel = QLabel("Export Format")
        self.exampleNumInput = QSpinBox()
        self.exampleNumInput.setRange(1, 10000)
        self.exampleNumInput.setValue(3)
        self.exportFormatInput = QComboBox()
        self.exportFormatInput.addItems(["Binary SD-Card (Recommended)", "C++ Raw", "JSON"])
        
        # create help buttons for sample and export format
        exampleNumLabelHelp = self.createHelpButton("exampleNumLabel")
        exportFormatLabelHelp = self.createHelpButton("exportFormat")
        sampleRow = QHBoxLayout()
        sampleRow.setSpacing(6)
        sampleRow.addWidget(exampleNumLabel)
        sampleRow.addWidget(exampleNumLabelHelp)
        sampleRow.addStretch()
        layout.addLayout(sampleRow, 2, 0)

        # create export format row
        exportFormatRow = QHBoxLayout()
        exportFormatRow.setSpacing(6)
        exportFormatRow.addWidget(exportFormatLabel)
        exportFormatRow.addWidget(exportFormatLabelHelp)
        exportFormatRow.addStretch()
        layout.addLayout(exportFormatRow, 2, 1)
        
        # add inputs to layout
        layout.addWidget(self.exampleNumInput, 3, 0)
        layout.addWidget(self.exportFormatInput, 3, 1)
        layout.setRowStretch(4, 1)
        
        # create result box
        self.resultBox = QGroupBox("Result Preview - only shows 3 samples")
        self.resultText = QTextEdit("Loading export result..")
        self.resultText.setReadOnly(True)
        resultLayout = QHBoxLayout()
        resultLayout.addWidget(self.resultText, 0)
        self.resultBox.setLayout(resultLayout)
        layout.addWidget(self.resultBox, 4, 0, 1, 2)
        
        # create cancel and export buttons
        buttonsLayout = QHBoxLayout()
        cancelButton = QPushButton("Cancel")
        exportButton = QPushButton("Export")
        self.progressLabel = QLabel("Click Export to begin.")
        self.progressLabel.setWordWrap(True)
        buttonsLayout.addWidget(self.progressLabel)
        buttonsLayout.addStretch()
        buttonsLayout.addWidget(exportButton)
        buttonsLayout.addWidget(cancelButton)
        layout.addLayout(buttonsLayout, 5, 0, 1, 2)
        
        # connections
        cancelButton.clicked.connect(self.exportMenu.close)
        exportButton.clicked.connect(self.handleExport)
        self.trajectoryNameInput.textChanged.connect(self.refreshResult)
        self.trajectoryVersionInput.valueChanged.connect(self.refreshResult)
        self.exampleNumInput.valueChanged.connect(self.refreshResult)
        self.exportFormatInput.currentIndexChanged.connect(self.refreshResult)
        self.refreshResult()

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
            case "exampleNumLabel":
                finalButton.setAccessibleName("About Sample Label")
                finalButton.setToolTip("""
                    This is the total number of samples that are shown in the result preview below.
                    It is NOT the total number of samples that are exported, that is a final, set
                    number that is determined by TOPP-RA. This is simply for simplified viewing
                    of the result preview, and has no effect on the actual export.
                """)
            case "exportFormat":
                finalButton.setAccessibleName("About Export Format")
                finalButton.setToolTip("""
                    There are three export formats available: Binary SD-Card (Recommended), C++ Raw, and JSON.
                    The Binary SD-Card format is the recommended format for exporting trajectories to be used on the robot.
                    It exports directly to the SD card in a binary format to be read by the robot in an optimal manner.
                    
                    The C++ Raw format is a raw C++ file that can be used for debugging or other purposes. This format can
                    be used to just save the data directly to the Vex V5 Brain, but it is slightly less efficient to upload,
                    since it requires rebuilding the entire program on every upload you do.
                    
                    The JSON format is a human-readable format that can be used for debugging or other purposes. This is helpful
                    for getting a quick look at the data or using it in a Python script to compare to other data. However, it is
                    not recommended to use on the actual robot, as it is not very efficient to read and parse the file.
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
