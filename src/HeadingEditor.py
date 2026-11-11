from PySide6.QtWidgets import QComboBox, QGroupBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QHBoxLayout, QWidget, QDoubleSpinBox, QLabel
from PySide6.QtCore import QSignalBlocker

class HeadingEditor(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.segments = [{
            "end_u": 1.0,
            "type": "Constant",
            "settings": 90.0,
            }
        ]
        
        layout = QVBoxLayout(self)
        
        split_layout = QHBoxLayout()
        self.split_button = QPushButton("Split Heading at u =")
        self.split_button.clicked.connect(lambda: self.split_segment(self.split_input.value()))
        self.split_input = QDoubleSpinBox()
        self.split_input.setRange(0.0, 1.0)
        self.split_input.setSingleStep(0.01)
        self.split_input.setDecimals(2)
        self.split_input.setValue(0.5)
        
        split_layout.addWidget(self.split_button)
        split_layout.addWidget(self.split_input)
        layout.addLayout(split_layout)
        
        self.table = QTableWidget()
        self.table.setColumnCount(4)
        self.table.setColumnWidth(0, 50) # start u
        self.table.setColumnWidth(1, 50) # end u
        self.table.setColumnWidth(2, 110) # heading type
        self.table.setColumnWidth(3, 50) # delete
        self.table.setHorizontalHeaderLabels(["Start u", "End u", "Type", "Delete"])
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        layout.addWidget(self.table)
        
        self.settings_box = QGroupBox("Heading Settings")
        settings_layout = QVBoxLayout(self.settings_box)
        
        self.heading_input = QDoubleSpinBox()
        self.heading_input.setRange(-360.0, 360.0)
        self.heading_input.setDecimals(2)
        self.heading_input.setSuffix("°")
        settings_layout.addWidget(self.heading_input)
        
        self.settings_note = QLabel()
        self.settings_note.setWordWrap(True)
        settings_layout.addWidget(self.settings_note)
        
        layout.addWidget(self.settings_box)
        
        self.table.currentCellChanged.connect(self.refresh_settings)
        self.heading_input.valueChanged.connect(self.set_constant_heading)
        
        self.refresh_table()
        self.table.selectRow(0)
        
    def refresh_settings(self):
        row = self.table.currentRow()
        if not 0  <= row < len(self.segments):
            self.settings_box.setTitle("Heading Settings")
            self.heading_input.hide()
            self.settings_note.setText("Select a segment to edit its heading settings")
            return
        
        segment = self.segments[row]
        start_u = 0.0 if row == 0 else self.segments[row - 1]["end_u"]
        end_u = segment["end_u"]
        mode = segment["type"]
        
        self.settings_box.setTitle(f"{mode.upper()} u = {start_u:.2f} -> {end_u:.2f}")
        self.heading_input.hide()
        
        if mode != "Constant":
            self.settings_note.setText(f"I will come back to this later")
            return
        
        if any(previous["type"] != "Constant" for previous in self.segments[:row]):
            self.settings_note.setText(
                "Heading is locked by the previous segment."
                "Its ending heading is not here yet bc i havent done it yet"
            )
            return
        
        with QSignalBlocker(self.heading_input):
            self.heading_input.setValue(self.segments[0]["settings"])    
            
        self.heading_input.setReadOnly(row != 0)
        self.heading_input.show()
        
        if row == 0:
            self.settings_note.setText("This angle is held throughout the segment")
        else:
            self.settings_note.setText("This angle is locked by the previous segment")
            
    def set_constant_heading(self, heading):
        if self.table.currentRow() == 0 and self.segments[0]["type"] == "Constant":
            self.segments[0]["settings"] = heading
        
        
    def refresh_table(self):
        self.table.setRowCount(len(self.segments))
        start_u = 0.0

        # first two columns are text boxes
        for row, segment in enumerate(self.segments):
            self.table.setItem(
                row, 0, QTableWidgetItem(f"{start_u:.2f}")
            )
            self.table.setItem(
                row, 1, QTableWidgetItem(f"{segment['end_u']:.2f}")
            )

            # third box is dropdown for heading type
            dropdown = QComboBox()
            dropdown.addItems(["Constant", "Tangent", "Linear", "Lock"])
            dropdown.setCurrentText(segment["type"])

            dropdown.currentTextChanged.connect(
                lambda heading_type, current_segment=segment:
                    self.set_heading_type(current_segment, heading_type)
            )

            self.table.setCellWidget(row, 2, dropdown)
            start_u = segment["end_u"]

            # fourth box is delete button
            delete_button = QPushButton("  -  ")
            delete_button.setStyleSheet("QPushButton { background-color: transparent; } QPushButton::hover { background-color: #2e2e2e; }")
            delete_button.clicked.connect(lambda checked=False, r=row: self.delete_segment(r))
            self.table.setCellWidget(row, 3, delete_button)
        self.refresh_settings()

    def delete_segment(self, row):
        if len(self.segments) <= 1 or not 0 <= row < len(self.segments):
            return
        
        if row > 0:
            self.segments[row - 1]["end_u"] = self.segments[row]["end_u"]
            
        del self.segments[row]
        self.refresh_table()
        self.table.selectRow(max(0, row - 1))

    def set_heading_type(self, segment, heading_type):
        segment["type"] = heading_type
        self.refresh_table()

    def split_segment(self, u_value):
        if not 0.0 < u_value < 1.0:
            return
        
        for i, segment in enumerate(self.segments):
            if u_value < segment['end_u']:
                new_segment = {
                    "end_u": segment['end_u'],
                    "type": segment['type'],
                    "settings": segment['settings']
                }
                segment['end_u'] = u_value
                self.segments.insert(i + 1, new_segment)
                break
            if u_value == segment['end_u']:
                break
        
        self.refresh_table()