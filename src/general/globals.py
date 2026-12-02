from motion import PreparedSpline, ConstantHeadingSetting, LinearHeadingSetting

# The active path accessed from the editor, used for TOPP-RA
active_path: tuple[PreparedSpline, ConstantHeadingSetting | LinearHeadingSetting] | None = None

# This is the current view mode of the application, it can either be `path` mode or `flag` mode.
currentViewMode = "Pathing" # "Flagging"

# The total number of milliseconds per sample
MS_PER_SAMPLE = 10 