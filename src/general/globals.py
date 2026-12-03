from motion import PreparedSpline, ConstantHeadingSetting, LinearHeadingSetting
from typing import TYPE_CHECKING

# The active path accessed from the editor, used for TOPP-RA
active_path: tuple[PreparedSpline, ConstantHeadingSetting | LinearHeadingSetting] | None = None

# This is the current view mode of the application, it can either be `path` mode or `flag` mode.
currentViewMode = "Pathing" # "Flagging"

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