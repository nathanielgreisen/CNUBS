from motion import PreparedSpline, ConstantHeadingSetting, LinearHeadingSetting
from typing import TYPE_CHECKING

# The active path accessed from the editor, used for TOPP-RA
active_path: tuple[PreparedSpline, ConstantHeadingSetting | LinearHeadingSetting] | None = None

# The current control points
points = []

# This is the current view mode of the application, it can either be `path` mode or `flag` mode.
currentViewMode = "Pathing" # OR "Flagging"

# The total number of milliseconds per sample
MS_PER_SAMPLE = 10 

# This section prevents vscode from thinking fieldimage is None even though it is on init
if TYPE_CHECKING:
    from gui.FieldImage import FieldImage

# The current field image
fieldImageRef: "FieldImage | None" = None

def get_field_image() -> "FieldImage":
    field_image = fieldImageRef
    if field_image is None: # there is still error checking, so it is safe (i think lol)
        raise RuntimeError("FieldImage has not been initialized yet")
    return field_image

# The current flag settings, which is a dictionary of flag IDs to their corresponding settings.
flags = {
    0: { # u = 0.00
        "heading": {"mode": "constant", "angle_deg": 0.0},
        "functions": []
    },
    50: { # u = 0.50
        "heading": {"mode": "linear", "end_angle_deg": 90.0},
        "functions": [
            {"id": 1, "function": "lift_arm", "args": {"height": 0.0}},
            {"id": 2, "function": "set_claw", "args": {"open": True}}
        ]
    },
    51: { # u = 0.51
        "heading": None,
        "functions": []
    }
}