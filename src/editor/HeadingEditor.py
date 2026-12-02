from PySide6.QtWidgets import QComboBox, QGroupBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QHBoxLayout, QWidget, QDoubleSpinBox, QLabel, QMessageBox
from PySide6.QtCore import QSignalBlocker, Signal
from motion import constantHeading, linearHeading, ConstantHeadingSetting, LinearHeadingSetting
from math import degrees, tau, remainder, radians, ceil

TRACKING_MODES = ("Tangent", "Lock")

# This class is responsible for editing the heading segments of the path at any given u
# It is extremely unreadable and I am concerned for my health
# I need to refactor it but I dont even know where to start ngl
class HeadingEditor(QWidget):
    segmentsChanged = Signal()
    def __init__(self, tangent_at_u, lock_at_u, parent=None):
        super().__init__(parent)
        self.tangent_at_u = tangent_at_u  # function to get the tangent heading at a given u
        self.lock_at_u = lock_at_u  # function to lock the heading at a given u
        # The list of segments
        self.segments = [{ # basic settings and the default segment
            "end_u": 1.0,
            "type": "Constant",
            "settings": {"start_angle": 90.0, "end_angle": 90.0},
            }
        ]
        
        layout = QVBoxLayout(self) # main layout
        
        #Split button, text and input
        split_layout = QHBoxLayout()
        self.split_button = QPushButton("Split Heading at u =")  # button
        self.split_button.clicked.connect(lambda: self.split_segment(self.split_input.value()))
        self.split_input = QDoubleSpinBox() # input
        self.split_input.setRange(0.0, 1.0)
        self.split_input.setSingleStep(0.01)
        self.split_input.setDecimals(2)
        self.split_input.setValue(0.5)
        split_layout.addWidget(self.split_button)
        split_layout.addWidget(self.split_input)
        layout.addLayout(split_layout) # add all
        
        # Table for segments
        self.table = QTableWidget()
        self.table.setColumnCount(4)
        self.table.setColumnWidth(0, 50) # start u
        self.table.setColumnWidth(1, 50) # end u
        self.table.setColumnWidth(2, 110) # heading type
        self.table.setColumnWidth(3, 50) # delete
        self.table.setHorizontalHeaderLabels(["Start u", "End u", "Type", "Delete"]) # The table header
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers) # read only
        self.table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows) # select entire rows instea of 1 cell
        self.table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection) # users can only select one row
        layout.addWidget(self.table)
        
        self.settings_box = QGroupBox("Heading Settings") 
        settings_layout = QVBoxLayout(self.settings_box)
        
        boundary_layout = QHBoxLayout()
        settings_layout.addLayout(boundary_layout)

        self.start_u_input = QDoubleSpinBox()
        self.end_u_input = QDoubleSpinBox()

        for spin_box, prefix in (
            (self.start_u_input, "Start u: "),
            (self.end_u_input, "End u: "),
        ):
            spin_box.setDecimals(2)
            spin_box.setSingleStep(0.01)
            spin_box.setKeyboardTracking(False)
            spin_box.setPrefix(prefix)
            boundary_layout.addWidget(spin_box)

        self.start_u_input.valueChanged.connect(self.set_start_u)
        self.end_u_input.valueChanged.connect(self.set_end_u)
        
        # Heading and end heading input boxes
        h_box_layout = QHBoxLayout()
        settings_layout.addLayout(h_box_layout)
        self.heading_input = QDoubleSpinBox()
        self.end_heading_input = QDoubleSpinBox()
        for spin_box in (self.heading_input, self.end_heading_input):
            spin_box.setRange(-360.0, 360.0)
            spin_box.setDecimals(2)
            spin_box.setPrefix("Start: ")
            spin_box.setSuffix("°")
            h_box_layout.addWidget(spin_box)
            
        self.end_heading_input.setPrefix("End: ") # end is only shown on linear segments
        
        # Target x and y input boxes for lock segments
        self.target_x_input = QDoubleSpinBox()
        self.target_y_input = QDoubleSpinBox()

        for spin_box, axis in (
            (self.target_x_input, "X"),
            (self.target_y_input, "Y"),
        ):
            spin_box.setRange(-1800.0, 1800.0)
            spin_box.setDecimals(2)
            settings_layout.addWidget(spin_box)
            spin_box.hide()

        self.target_x_input.valueChanged.connect(self.set_lock_target)
        self.target_y_input.valueChanged.connect(self.set_lock_target)
        
        # init note, this juts gives a lil bit of info to the user on what to do
        self.settings_note = QLabel()
        self.settings_note.setWordWrap(True)
        settings_layout.addWidget(self.settings_note)
        
        layout.addWidget(self.settings_box)
        
        # connections
        self.table.currentCellChanged.connect(self.refresh_settings)
        self.heading_input.valueChanged.connect(self.set_start_angle)
        self.end_heading_input.valueChanged.connect(self.set_end_angle)
        
        self.refresh_table()
        self.table.selectRow(0) # select first row by default
        
    # returns the starting heading of a segment
    def starting_heading(self, row):
        if row == 0:
            return self.segments[row]["settings"]["start_angle"]
        return self.ending_heading(row-1)
    
    # returns the raw heading of a segment at a given u
    def raw_tracking_heading(self, segment, u):
        settings = segment["settings"]

        if segment["type"] == "Lock":
            return self.lock_at_u(u, settings["target_x"], settings["target_y"])

        return self.tangent_at_u(u, settings.get("offset_degrees", 0.0))
    
    # returns the ending heading of the segment
    def ending_heading(self, row):
        for index in range(row, -1, -1):
            segment = self.segments[index]
            settings = segment["settings"]
            mode = segment["type"]

            if mode == "Linear":
                if not settings.get("auto_transition"):
                    return settings["end_angle"]

                incoming = self.starting_heading(index)
                following = self.segments[index + 1]
                target = self.raw_tracking_heading(following, segment["end_u"])
                if incoming is None or target is None:
                    return None

                return incoming + remainder(degrees(target) - incoming, 360.0)

            if mode in TRACKING_MODES:
                angle = self.tracking_heading_at_u(index, segment["end_u"])
                return None if angle is None else degrees(angle)
            
            if mode != "Constant":
                return None

            if index == 0:
                return settings["start_angle"]

        return None

    def tracking_heading_at_u(self, row, u):
        start_u = self.segments[row - 1]["end_u"]
        start_angle = self.starting_heading(row)
        if start_angle is None:
            return None

        heading = radians(start_angle)
        if u == start_u:
            return heading

        segment = self.segments[row]
        steps = max(1, ceil((u - start_u) / 0.01))

        for step in range(1, steps + 1):
            sample_u = start_u + (u - start_u) * (step / steps)
            target = self.raw_tracking_heading(segment, sample_u)
            if target is None:
                return None
            heading += remainder(target - heading, tau)

        return heading

    def heading_at_u(self, u):
        start_u = 0.0

        for row, segment in enumerate(self.segments):
            end_u = segment["end_u"]
            if u < end_u or row == len(self.segments) - 1:
                mode = segment["type"]

                if mode in TRACKING_MODES:
                    return self.tracking_heading_at_u(row, u)

                start_angle = self.starting_heading(row)
                if start_angle is None:
                    return None

                if mode == "Constant":
                    return constantHeading(ConstantHeadingSetting(start_angle))

                if mode == "Linear":
                    end_angle = self.ending_heading(row)
                    if end_angle is None:
                        return None
                    local_u = (u - start_u) / (end_u - start_u)
                    return linearHeading(
                        LinearHeadingSetting(start_angle, end_angle),
                        local_u,
                    )

                return None

            start_u = end_u

        return None

    # refreshes the settings box based on the selected segment
    def refresh_settings(self):
        # get the selected row and check if its valid
        row = self.table.currentRow()
        if not 0 <= row < len(self.segments):
            self.settings_box.setTitle("Heading Settings") # i dont think this will ever happen but just in case ig
            self.settings_note.setText("Select a segment to edit its heading.")
            self.start_u_input.hide()
            self.end_u_input.hide()
            self.heading_input.hide()
            self.end_heading_input.hide()
            return

        # get the segment and its settings
        segment = self.segments[row]
        start_u = 0.0 if row == 0 else self.segments[row - 1]["end_u"]
        end_u = segment["end_u"]
        row_count = len(self.segments)

        with QSignalBlocker(self.start_u_input), QSignalBlocker(self.end_u_input):
            self.start_u_input.setRange(
                row / 100,
                (100 - (row_count - row)) / 100 if row > 0 else 0.0,
            )
            self.start_u_input.setValue(start_u)

            self.end_u_input.setRange(
                (row + 1) / 100 if row < row_count - 1 else 1.0,
                (100 - (row_count - row - 1)) / 100,
            )
            self.end_u_input.setValue(end_u)

        self.start_u_input.setReadOnly(row == 0)
        self.end_u_input.setReadOnly(row == row_count - 1)
        self.start_u_input.show()
        self.end_u_input.show()
        
        mode = segment["type"]
        if mode in TRACKING_MODES: # if the segment is a tracking segment, hide the heading inputs and show the tracking note
            self.heading_input.hide()

        self.end_heading_input.setVisible( # show end heading input if segment is linear and not linked to tangent or lock
            mode == "Linear" and not segment["settings"].get("auto_transition")
        )
        self.target_x_input.setVisible(mode == "Lock")
        self.target_y_input.setVisible(mode == "Lock")
        self.settings_box.setTitle(f"{mode.upper()} | u: {start_u:.2f} -> {end_u:.2f}") # ooo fancy title

        # show x and y inputs for lock segments
        if mode == "Lock":
            settings = segment["settings"]
            with QSignalBlocker(self.target_x_input), QSignalBlocker(self.target_y_input):
                self.target_x_input.setValue(settings["target_x"])
                self.target_y_input.setValue(settings["target_y"])

            self.settings_note.setText("Faces this field position while moving.")
            return

        if mode == "Tangent": # yayayay tangent finally added
            self.settings_note.setText("Follows the path tangent.")
            return

        # show the correct input boxes and set their values
        is_linear = mode == "Linear"
        start_angle = self.starting_heading(row)
        
        # show the heading input box if the starting angle is available
        self.heading_input.setVisible(start_angle is not None)

        # show the start angle input box if the starting angle is available
        if start_angle is not None:
            self.heading_input.setPrefix("Start angle: " if is_linear else "Heading: ")
            with QSignalBlocker(self.heading_input): # block signals to prevent triggering valueChanged when setting the value
                self.heading_input.setValue(start_angle)
            self.heading_input.setReadOnly(row != 0)
            self.heading_input.show()
            
        # if the segment is linked to a tangent segment then show the tangent heading
        if segment["settings"].get("auto_transition"):
            next_mode = self.segments[row + 1]["type"]
            target = self.ending_heading(row)
            if target is None:
                self.settings_note.setText(f"{next_mode} heading is unavailable at the handoff.")
            else:
                self.settings_note.setText(
                    f"Turns to {target:.2f}° at u = {end_u:.2f}, then switches to {next_mode}."
                )
            return

        # show the end angle input box if the segment is linear
        if is_linear:
            with QSignalBlocker(self.end_heading_input): # block signals to prevent triggering valueChanged when setting the value
                self.end_heading_input.setValue(segment["settings"]["end_angle"])
            self.end_heading_input.show()

        # some notes to give to users in case of problems or just a bit of info
        if start_angle is None: # no starting angle
            note = "The previous segment's ending angle is unavailable"
        elif row > 0: # not the first segment
            note = "The starting angle is locked to the previous segment's ending angle"
        elif is_linear: # first segment and linear
            note = "Set the angles at the beginning and end of this segment"
        else: # first segment and constant
            note = "This angle is held throughout the segment"

        self.settings_note.setText(note) # set the text

    # sets the starting angle of the first segment
    def set_start_angle(self, angle):
        if self.table.currentRow() == 0:
            segment = self.segments[0]
            if segment["type"] in ("Constant", "Linear"):
                segment["settings"]["start_angle"] = angle
                self.segmentsChanged.emit()

    # sets the ending angle of the first segment
    def set_end_angle(self, angle):
        row = self.table.currentRow()
        if 0 <= row < len(self.segments):
            segment = self.segments[row]
            if segment["type"] == "Linear":
                segment["settings"]["end_angle"] = angle
                self.segmentsChanged.emit()
        
    # sets the target position for a lock segment
    def set_lock_target(self, _value=None):
        row = self.table.currentRow()
        if not 0 <= row < len(self.segments):
            return

        segment = self.segments[row]
        if segment["type"] != "Lock":
            return

        segment["settings"]["target_x"] = self.target_x_input.value()
        segment["settings"]["target_y"] = self.target_y_input.value()
        self.segmentsChanged.emit()
        
    def selected_lock_target(self):
        row = self.table.currentRow()
        if not 0 <= row < len(self.segments):
            return None

        segment = self.segments[row]
        if segment["type"] != "Lock":
            return None

        settings = segment["settings"]
        return settings["target_x"], settings["target_y"]

    def move_lock_target(self, x, y):
        if self.selected_lock_target() is None:
            return

        with QSignalBlocker(self.target_x_input), QSignalBlocker(self.target_y_input):
            self.target_x_input.setValue(x)
            self.target_y_input.setValue(y)

        self.set_lock_target()
        
    def set_start_u(self, value):
        row = self.table.currentRow()
        if row > 0:
            self.set_split_boundary(row, value)

    def set_end_u(self, value):
        row = self.table.currentRow()
        if 0 <= row < len(self.segments) - 1:
            self.set_split_boundary(row + 1, value)

    def set_split_boundary(self, boundary, value):
        # The first boundary is implicit. Each row stores only its end.
        ticks = [0] + [round(segment["end_u"] * 100) for segment in self.segments]
        last = len(ticks) - 1

        if not 0 < boundary < last:
            return

        # Leave at least one tick for each row on either side.
        minimum = boundary
        maximum = 100 - (last - boundary)
        ticks[boundary] = max(minimum, min(round(value * 100), maximum))

        # Move any neighbors that would overlap the edited boundary.
        for index in range(boundary - 1, 0, -1):
            ticks[index] = min(ticks[index], ticks[index + 1] - 1)

        for index in range(boundary + 1, last):
            ticks[index] = max(ticks[index], ticks[index - 1] + 1)

        for row, segment in enumerate(self.segments):
            start_u = ticks[row] / 100
            end_u = ticks[row + 1] / 100
            segment["end_u"] = end_u
            self.table.setItem(row, 0, QTableWidgetItem(f"{start_u:.2f}"))
            self.table.setItem(row, 1, QTableWidgetItem(f"{end_u:.2f}"))

        self.segmentsChanged.emit()
        
    # refreshes the table to show the current segments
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
            
            # check if the segment is linked to a tangent segment
            linked = segment["settings"].get("auto_transition", False)

            # third box is dropdown for heading type
            dropdown = QComboBox()
            if linked:
                dropdown.addItem(f"Linear -> {self.segments[row + 1]['type']}")
                dropdown.setEnabled(False)
            else:
                dropdown.addItems(["Constant", "Tangent", "Linear", "Lock"])
                dropdown.setCurrentText(segment["type"])

            dropdown.currentTextChanged.connect( # connects to dropdown to update segment type
                lambda heading_type, current_segment=segment:
                    self.set_heading_type(current_segment, heading_type)
            )

            self.table.setCellWidget(row, 2, dropdown)
            start_u = segment["end_u"]

            # fourth box is delete button
            delete_button = QPushButton("  -  ")
            delete_button.setEnabled(not linked) # disable delete button if linked to tangent bc its required
            delete_button.setStyleSheet("QPushButton { background-color: transparent; } QPushButton::hover { background-color: #2e2e2e; }")
            delete_button.clicked.connect(lambda checked=False, r=row: self.delete_segment(r))
            self.table.setCellWidget(row, 3, delete_button)
        self.refresh_settings()

    # deletes a segment from the list
    def delete_segment(self, row):
        if len(self.segments) <= 1 or not 0 <= row < len(self.segments):
            return

        segment = self.segments[row]
        if segment["settings"].get("auto_transition"):
            return

        # if the segment is a tangent segment, delete the previous segment as well to keep the heading range intact
        first_row = row - 1 if segment["type"] in TRACKING_MODES else row
        if first_row == 0 and row == len(self.segments) - 1:
            QMessageBox.information(
                self,
                "Heading segments",
                "Change the tracking row to another type to keep one heading range",
            )
            return

        if first_row > 0: # if the first row is not the first segment, set the end_u of the previous segment to the end_u of the deleted segment
            self.segments[first_row - 1]["end_u"] = segment["end_u"]

        # update and refresesh
        del self.segments[first_row:row + 1]
        self.refresh_table()
        self.table.selectRow(max(0, first_row - 1))
        self.segmentsChanged.emit()

    # sets the heading type of a segment
    def set_heading_type(self, segment, heading_type):
        old_type = segment["type"]
        if old_type == heading_type or segment["settings"].get("auto_transition"):
            return

        row = next(i for i, item in enumerate(self.segments) if item is segment)
        was_tracking = old_type in TRACKING_MODES
        will_track = heading_type in TRACKING_MODES

        if will_track and not was_tracking:
            start_u = 0.0 if row == 0 else self.segments[row - 1]["end_u"]
            start_tick = round(start_u * 100)
            end_tick = round(segment["end_u"] * 100)
            width = end_tick - start_tick

            if width < 2:
                self.refresh_table()
                QMessageBox.information(
                    self,
                    "Heading transition",
                    "Make this range at least 0.02 wide to fit both rows.",
                )
                return

            transition_width = max(1, round(width * 0.10))
            self.segments.insert(row, {
                "end_u": (start_tick + transition_width) / 100,
                "type": "Linear",
                "settings": {
                    "start_angle": segment["settings"]["start_angle"],
                    "auto_transition": True,
                },
            })
            row += 1

        elif was_tracking and not will_track:
            transition = self.segments.pop(row - 1)
            segment["settings"]["start_angle"] = transition["settings"]["start_angle"]
            row -= 1

        if heading_type == "Lock":
            segment["settings"].setdefault("target_x", 0.0)
            segment["settings"].setdefault("target_y", 600.0)

        segment["type"] = heading_type
        self.refresh_table()
        self.table.selectRow(row)
        self.segmentsChanged.emit()

    def split_segment(self, u_value):
        if not 0.0 < u_value < 1.0:
            return # do not split if u_value is not possible
        
        # find the segment that contains the u_value and split it into two segments
        for i, segment in enumerate(self.segments):
            if u_value < segment['end_u']:
                # check if the segment is linked to a tangent segment or if it is a tangent segment
                if segment["settings"].get("auto_transition") or segment["type"] in TRACKING_MODES:
                    QMessageBox.information(
                        self,
                        "Tracking heading",
                        "Change the tracking row to another type before splitting this range",
                    )
                    return
                new_segment = { # create the new segment
                    "end_u": segment['end_u'],
                    "type": segment['type'],
                    "settings": segment['settings'].copy()
                }
                # if it is linear, set the end angle of the first segment to the heading at that split point
                if segment["type"] == "Linear":
                    split_heading = self.heading_at_u(u_value)
                    if split_heading is None: # i don think this should happen
                        return
                    segment["settings"]["end_angle"] = degrees(split_heading)
                    
                segment['end_u'] = u_value
                self.segments.insert(i + 1, new_segment)
                break
            if u_value == segment['end_u']:
                break
        
        self.refresh_table()
        self.segmentsChanged.emit()