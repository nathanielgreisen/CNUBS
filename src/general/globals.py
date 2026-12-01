from motion import PreparedSpline, ConstantHeadingSetting, LinearHeadingSetting

# The active path accessed from the editor, used for TOPP-RA
active_path: tuple[PreparedSpline, ConstantHeadingSetting | LinearHeadingSetting] | None = None
